#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <optional>
#include <string>

#include "dashboardview.hpp"
#include "framebuffer.hpp"
#include "localizationinternal.hpp"
#include "odyssey/dashboard.hpp"
#include "odyssey/localization.hpp"
#include "odyssey/util.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include "selectionfile.hpp"

// ----------------------------------------------------------------------------
// The brain-screen dashboard: a low-priority task that gathers robot state
// into a snapshot, renders it with dashboard::View into an off-screen
// framebuffer, and blits the whole frame with pros::screen::copy_area. It
// never uses pros::screen's text functions, which leak their formatted
// string on every call and treat it as a printf format.
// ----------------------------------------------------------------------------

namespace odyssey {
namespace {

constexpr std::uint32_t kInputPeriodMs = 20;
// the controller screen drops writes closer together than ~50 ms
constexpr std::uint32_t kControllerWriteGapMs = 100;
// after our last controller write, before the caller of pauseDashboard() can write its own
constexpr std::uint32_t kControllerSettleMs = 50;
// pauseDashboard() gives up waiting for the task after this long
constexpr std::uint32_t kPauseTimeoutMs = 500;
constexpr std::uint32_t kPausePollMs = 5;
constexpr std::size_t kControllerColumns = 15;
constexpr int kControllerLines = 2;
constexpr const char* kSelectionFile = "/usd/odyssey_auton.txt";
constexpr std::size_t kSelectionFileBytes = 1024;

// written once by startDashboard before the task starts, then read-only
std::atomic<AutonSelector*> selectorPointer {nullptr};
DashboardConfig dashboardConfig;
dashboard::View* view = nullptr;
dashboard::Framebuffer* framebuffer = nullptr;
pros::Task* dashboardTask = nullptr;
std::atomic<bool> active {false};
// pauseDashboard() hands work to the task without sharing a lock: it counts a
// request, and the task, which does every controller-screen write itself,
// publishes the last request it has honored. A caller that is deleted mid-wait
// leaves nothing behind.
std::atomic<std::uint32_t> pauseRequested {0};
std::atomic<std::uint32_t> pauseAcknowledged {0};
// true between the end of a paused iteration (controller released) and the
// start of the next, so a repeated pause can return without waiting
std::atomic<bool> idle {false};
// the dashboard task's own handle, set when it starts
std::atomic<pros::task_t> dashboardHandle {nullptr};

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// state owned by the dashboard task: only dashboardLoop and what it calls touch these
std::optional<LocalizationConfig> localizationConfig;
// the generation localizationConfig was copied at (see localizationinternal.hpp)
std::uint32_t configCopyGeneration = 0;
std::int32_t lastPressCount = 0;
bool previousLeft = false;
bool previousRight = false;
std::string controllerSent[kControllerLines];
bool controllerOwned = false;
std::uint32_t lastControllerWriteMs = 0;
// set when the screen was left to someone else: redraw and ignore presses made meanwhile
bool resumePending = true;

/** autonomous is running under competition control: the selection is frozen */
bool selectionLocked() {
    return pros::competition::is_autonomous() && !pros::competition::is_disabled();
}

/** the controller arrows may change the auton: connected to a field or switch and disabled */
bool controllerSelecting() {
    return dashboardConfig.controllerSelection && pros::competition::is_connected() &&
           pros::competition::is_disabled();
}

// ---------------------------------------------------------------------------
// selection persistence on the micro SD card
// ---------------------------------------------------------------------------

void restoreSelection(AutonSelector& selector) {
    if (!pros::usd::is_installed()) return;
    std::FILE* file = std::fopen(kSelectionFile, "r");
    if (file == nullptr) return;
    // a name plus an index fits easily; anything longer isn't ours
    char buffer[kSelectionFileBytes] = {};
    const std::size_t length = std::fread(buffer, 1, sizeof(buffer) - 1, file);
    std::fclose(file);

    std::vector<std::string> names;
    for (std::size_t i = 0; i < selector.size(); i++) names.push_back(selector.at(i).name);
    const std::optional<std::size_t> index = selectionfile::resolve(std::string(buffer, length), names);
    if (index) selector.select(*index);
}

void saveSelection(const AutonSelector& selector) {
    const Auton* auton = selector.selected();
    if (!dashboardConfig.rememberSelection || auton == nullptr || !pros::usd::is_installed()) return;
    std::FILE* file = std::fopen(kSelectionFile, "w");
    if (file == nullptr) return;
    // the index tells apart autons that share a name
    const std::string contents = selectionfile::format(auton->name, selector.selectedIndex());
    std::fputs(contents.c_str(), file);
    std::fclose(file);
}

// ---------------------------------------------------------------------------
// input
// ---------------------------------------------------------------------------

void pollTouch(AutonSelector& selector) {
    const pros::screen_touch_status_s_t touch = pros::screen::touch_status();
    if (touch.touch_status == pros::E_TOUCH_ERROR || touch.press_count == lastPressCount) return;
    lastPressCount = touch.press_count; // a new press since the last poll
    if (selectionLocked()) return;
    switch (view->hitTest(touch.x, touch.y)) {
        case dashboard::TouchTarget::Previous: selector.previous(); break;
        case dashboard::TouchTarget::Next: selector.next(); break;
        case dashboard::TouchTarget::None: break;
    }
}

void pollController(AutonSelector& selector) {
    // our own edge detection: get_digital_new_press shares its state with
    // every caller, so using it here could swallow the driver code's presses
    const bool left = controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT) == 1;
    const bool right = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT) == 1;
    if (controllerSelecting()) {
        if (left && !previousLeft) selector.previous();
        if (right && !previousRight) selector.next();
    }
    previousLeft = left;
    previousRight = right;
}

// ---------------------------------------------------------------------------
// controller screen
// ---------------------------------------------------------------------------

std::string controllerLine(std::string text) {
    text.resize(kControllerColumns, ' ');
    return text;
}

/** mirror the selection on the controller while it can be changed, then clear it */
void updateControllerScreen(const AutonSelector& selector, std::uint32_t nowMs) {
    if (!dashboardConfig.controllerDisplay) return;
    std::string desired[kControllerLines];
    if (controllerSelecting()) {
        if (!controllerOwned) {
            controllerOwned = true;
            for (std::string& sent : controllerSent) sent.clear(); // force a rewrite
        }
        const Auton* auton = selector.selected();
        desired[0] = controllerLine(auton == nullptr
                                        ? "AUTON"
                                        : "AUTON " + std::to_string(selector.selectedIndex() + 1) +
                                              "/" + std::to_string(selector.size()));
        desired[1] = controllerLine(auton == nullptr ? "NONE" : auton->name);
    } else if (controllerOwned) {
        for (std::string& line : desired) line = controllerLine("");
    } else {
        return;
    }

    if (nowMs - lastControllerWriteMs >= kControllerWriteGapMs) {
        for (int line = 0; line < kControllerLines; line++) {
            if (desired[line] == controllerSent[line]) continue;
            if (controller.set_text(line, 0, desired[line]) == 1) controllerSent[line] = desired[line];
            lastControllerWriteMs = nowMs;
            break; // one write per gap
        }
    }
    if (!controllerSelecting() && controllerSent[0] == desired[0] && controllerSent[1] == desired[1])
        controllerOwned = false; // cleared; leave the controller screen to the user
}

/**
 * Blank the lines the dashboard wrote and give the controller screen back.
 * Blocks the dashboard task (about 250 ms at worst) to keep the controller's
 * write gap, so whoever paused the dashboard can write its own text as soon
 * as the pause is acknowledged. Runs only on the dashboard task.
 */
void releaseControllerScreen() {
    if (!controllerOwned) return;
    const std::string blank = controllerLine("");
    for (int line = 0; line < kControllerLines; line++) {
        if (controllerSent[line].empty() || controllerSent[line] == blank) continue; // nothing there
        const std::uint32_t sinceWriteMs = pros::millis() - lastControllerWriteMs;
        if (sinceWriteMs < kControllerWriteGapMs) pros::delay(kControllerWriteGapMs - sinceWriteMs);
        controller.clear_line(static_cast<std::uint8_t>(line));
        lastControllerWriteMs = pros::millis();
    }
    if (pros::millis() - lastControllerWriteMs < kControllerSettleMs)
        pros::delay(kControllerSettleMs);
    controllerOwned = false;
    for (std::string& sent : controllerSent) sent.clear();
}

// ---------------------------------------------------------------------------
// snapshot
// ---------------------------------------------------------------------------

const char* modeLabel(LocalizationMode mode) {
    switch (mode) {
        case LocalizationMode::DISABLED: return "DISABLED";
        case LocalizationMode::SHADOW: return "SHADOW";
        case LocalizationMode::CORRECTION: return "CORRECTION";
    }
    return "";
}

const char* stateLabel(LocalizationState state) {
    switch (state) {
        case LocalizationState::UNINITIALIZED: return "IDLE";
        case LocalizationState::ODOMETRY_ONLY: return "ODOM ONLY";
        case LocalizationState::DEGRADED: return "DEGRADED";
        case LocalizationState::TRACKING: return "TRACKING";
    }
    return "";
}

const char* rejectionLabel(mcl::ObservationRejection rejection) {
    switch (rejection) {
        case mcl::ObservationRejection::NONE: return "OK";
        case mcl::ObservationRejection::DISABLED: return "OFF";
        case mcl::ObservationRejection::INVALID_INDEX: return "BAD INDEX";
        case mcl::ObservationRejection::NONFINITE: return "NO READING";
        case mcl::ObservationRejection::OUT_OF_RANGE: return "RANGE";
        case mcl::ObservationRejection::LOW_CONFIDENCE: return "LOW CONF";
        case mcl::ObservationRejection::NO_MAP_INTERSECTION: return "NO WALL";
        case mcl::ObservationRejection::EXPECTED_OUT_OF_RANGE: return "WALL FAR";
        case mcl::ObservationRejection::RESIDUAL_GATE: return "GATED";
        case mcl::ObservationRejection::OBLIQUE_INCIDENCE: return "ANGLE";
        case mcl::ObservationRejection::NEAR_CORNER: return "CORNER";
    }
    return "?";
}

dashboard::SensorSample toSample(const DistanceReading& reading) {
    dashboard::SensorSample sample;
    switch (reading.state) {
        case DistanceReading::State::Offline: sample.kind = dashboard::SensorSample::Kind::Offline; break;
        case DistanceReading::State::NoObject: sample.kind = dashboard::SensorSample::Kind::NoObject; break;
        case DistanceReading::State::Valid:
            sample.kind = dashboard::SensorSample::Kind::Distance;
            sample.inches = reading.inches;
            break;
    }
    return sample;
}

void addSensors(dashboard::Snapshot& snapshot, const LocalizationConfig& config,
                std::uint32_t configGeneration, const LocalizationStatus& status, const Pose& pose) {
    // label by direction, numbering duplicates ("FRONT 1", "FRONT 2")
    std::vector<std::string> labels;
    for (const DistanceSensorConfig& sensor : config.distanceSensors)
        labels.push_back(dashboard::directionLabel(sensor.model.yawDegrees));
    const bool judged = status.state != LocalizationState::UNINITIALIZED &&
                        status.mode != LocalizationMode::DISABLED;
    // With telemetry the status holds the exact raw reading the filter judged
    // for each sensor; show that beside its verdict. Only rows without one
    // (telemetry off, or a sensor disabled in its model, which the service
    // never reads) need a live reading, taken through the localization
    // service: it only touches the sensors while it runs, so the devices may
    // be gone once it has been stopped.
    const std::size_t judgedCount =
        judged ? std::min(status.sensors.size(), config.distanceSensors.size()) : 0;
    const auto filterRead = [&](std::size_t i) {
        return i < judgedCount && status.sensors[i].rejection != mcl::ObservationRejection::DISABLED;
    };
    bool needLive = false;
    for (std::size_t i = 0; i < config.distanceSensors.size(); i++)
        if (!filterRead(i)) needLive = true;
    std::vector<DistanceReading> readings;
    if (needLive) {
        std::uint32_t readingsGeneration = 0;
        readLocalizationDistances(readings, readingsGeneration);
        // readings from another configuration would be labeled with the wrong sensors
        if (readingsGeneration != configGeneration) readings.clear();
    }

    for (std::size_t i = 0; i < config.distanceSensors.size(); i++) {
        const DistanceSensorConfig& sensor = config.distanceSensors[i];
        dashboard::SensorReadout readout;
        readout.label = labels[i];
        if (std::count(labels.begin(), labels.end(), labels[i]) > 1) {
            const std::size_t ordinal =
                std::count(labels.begin(), labels.begin() + static_cast<std::ptrdiff_t>(i) + 1, labels[i]);
            readout.label += " " + std::to_string(ordinal);
        }

        dashboard::SensorEvidence evidence;
        if (filterRead(i)) {
            evidence.judged = toSample(interpretDistance(status.sensors[i].rawRangeMm));
            evidence.accepted = status.sensors[i].rejection == mcl::ObservationRejection::NONE;
            evidence.verdict = rejectionLabel(status.sensors[i].rejection);
        } else if (i < readings.size()) {
            evidence.live = toSample(readings[i]);
        }
        dashboard::chooseSensorReading(readout, evidence);

        if (readout.health == dashboard::SensorHealth::Raw ||
            readout.health == dashboard::SensorHealth::Accepted ||
            readout.health == dashboard::SensorHealth::Rejected) {
            // the ray from the sensor's mount, in the field frame
            const float cosine = std::cos(pose.theta);
            const float sine = std::sin(pose.theta);
            const float direction = pose.theta + mcl::sensorYawRadians(sensor.model);
            readout.originX = pose.x + sensor.model.offsetY * cosine + sensor.model.offsetX * sine;
            readout.originY = pose.y + sensor.model.offsetY * sine - sensor.model.offsetX * cosine;
            readout.endX = readout.originX + readout.rangeInches * std::cos(direction);
            readout.endY = readout.originY + readout.rangeInches * std::sin(direction);
            readout.hasRay = true;
        }
        snapshot.sensors.push_back(readout);
    }
}

dashboard::Snapshot gatherSnapshot(const AutonSelector& selector) {
    dashboard::Snapshot snapshot;
    const Pose pose = getLocalizationOutputPose(true); // the pose motions drive on
    snapshot.x = pose.x;
    snapshot.y = pose.y;
    snapshot.heading = 90.0f - radToDeg(pose.theta);

    const bool disabled = pros::competition::is_disabled();
    snapshot.matchState =
        disabled ? "DISABLED" : (pros::competition::is_autonomous() ? "AUTON" : "DRIVER");
    if (pros::competition::is_field_control()) snapshot.connection = "FIELD";
    else if (pros::competition::is_competition_switch()) snapshot.connection = "SWITCH";
    const double battery = pros::battery::get_capacity();
    snapshot.batteryPercent = std::isfinite(battery) ? static_cast<int>(std::lround(battery)) : -1;

    if (localizationConfig) {
        const LocalizationStatus status = getLocalizationStatus();
        // The service's configuration only changes while it is stopped, and a
        // status is published only by the running service (stopping replaces it
        // with an idle one). So if the generation is still the copy's after the
        // status was read, the status was published under this configuration;
        // otherwise skip localization for this frame and refetch on the next.
        if (localizationConfigGeneration() != configCopyGeneration) {
            localizationConfig.reset();
        } else {
            snapshot.localizationConfigured = true;
            snapshot.estimator =
                localizationConfig->estimator == LocalizationEstimator::KALMAN ? "KALMAN" : "MCL";
            snapshot.mode = modeLabel(status.mode);
            snapshot.state = stateLabel(status.state);
            snapshot.tracking = status.state == LocalizationState::TRACKING;
            if (status.state != LocalizationState::UNINITIALIZED) {
                snapshot.positionSigma = std::sqrt(std::max(status.varianceX, status.varianceY));
                snapshot.odometryOffset = status.odometryToLocalizedDistance;
            }
            snapshot.field = localizationConfig->field.segments;
            addSensors(snapshot, *localizationConfig, configCopyGeneration, status, pose);
        }
    }

    snapshot.autonCount = selector.size();
    snapshot.autonIndex = selector.selectedIndex();
    if (const Auton* auton = selector.selected()) {
        snapshot.autonName = auton->name;
        snapshot.autonDescription = auton->description;
    }
    snapshot.autonLocked = selectionLocked();
    snapshot.controllerSelecting = controllerSelecting();
    return snapshot;
}

// ---------------------------------------------------------------------------
// task
// ---------------------------------------------------------------------------

void dashboardLoop() {
    AutonSelector& selector = *selectorPointer.load(std::memory_order_acquire);
    std::size_t lastIndex = selector.selectedIndex();
    std::uint32_t lastRenderMs = 0;
    bool renderNow = true;
    dashboardHandle.store(pros::c::task_get_current());
    std::uint32_t wake = pros::millis();
    while (true) {
        // Clear idle before reading active: a pause that still sees idle set
        // stored active == false first, so this iteration sees it. Read the
        // request count before active: a request counted after we saw
        // active == true is then acknowledged on the next iteration.
        idle.store(false);
        const std::uint32_t requested = pauseRequested.load();
        const bool paused = !active.load();
        if (paused || requested != pauseAcknowledged.load()) {
            // A frame is never in flight here (each runs inside one
            // iteration), so once this is acknowledged nothing of ours is
            // drawn until resumeDashboard(). Also acknowledged when a resume
            // already followed the pause: the caller must not time out.
            releaseControllerScreen();
            resumePending = true; // redraw once resumed: the screen was the caller's meanwhile
            pauseAcknowledged.store(requested);
            if (paused) idle.store(true);
        }
        if (!paused) {
            const std::uint32_t nowMs = pros::millis(); // after any release: it blocks
            if (resumePending) {
                // ignore presses made while paused
                lastPressCount = pros::screen::touch_status().press_count;
                renderNow = true;
                resumePending = false;
            }
            // Refetch the copy only when the service was reconfigured. The
            // generation is an atomic, so checking it every frame is cheap.
            if (!localizationConfig || configCopyGeneration != localizationConfigGeneration())
                localizationConfig = getLocalizationConfigWithGeneration(configCopyGeneration);
            pollTouch(selector);
            pollController(selector);

            // a change from any source: touch, controller, or selectAuton()
            const std::size_t index = selector.selectedIndex();
            if (index != lastIndex) {
                lastIndex = index;
                saveSelection(selector);
                renderNow = true;
            }

            if (renderNow || nowMs - lastRenderMs >= dashboardConfig.refreshMs) {
                view->render(*framebuffer, gatherSnapshot(selector));
                pros::screen::copy_area(0, 0, dashboard::kScreenWidth - 1, dashboard::kScreenHeight - 1,
                                        framebuffer->data(), dashboard::kScreenWidth);
                lastRenderMs = nowMs;
                renderNow = false;
            }
            updateControllerScreen(selector, nowMs);
        }
        pros::Task::delay_until(&wake, kInputPeriodMs);
    }
}

} // namespace

bool startDashboard(std::vector<Auton> autons, DashboardConfig config) {
    if (selectorPointer.load() != nullptr) return false;
    // intentionally leaked: these live for the lifetime of the program
    AutonSelector* selector = new AutonSelector(std::move(autons));
    dashboardConfig = config;
    if (dashboardConfig.refreshMs < kInputPeriodMs) dashboardConfig.refreshMs = kInputPeriodMs;
    if (dashboardConfig.rememberSelection) restoreSelection(*selector);
    view = new dashboard::View({config.robotWidth, config.robotLength});
    framebuffer = new dashboard::Framebuffer(dashboard::kScreenWidth, dashboard::kScreenHeight);
    selectorPointer.store(selector, std::memory_order_release);
    active.store(true);
    // below the odometry and motion tasks, so drawing never delays control
    dashboardTask = new pros::Task(dashboardLoop, TASK_PRIORITY_DEFAULT - 2,
                                   TASK_STACK_DEPTH_DEFAULT, "odyssey dashboard");
    return true;
}

bool runSelectedAuton() {
    const AutonSelector* selector = selectorPointer.load(std::memory_order_acquire);
    return selector != nullptr && selector->run();
}

std::size_t getSelectedAuton() {
    const AutonSelector* selector = selectorPointer.load(std::memory_order_acquire);
    return selector != nullptr ? selector->selectedIndex() : 0;
}

bool selectAuton(std::size_t index) {
    AutonSelector* selector = selectorPointer.load(std::memory_order_acquire);
    return selector != nullptr && selector->select(index);
}

void pauseDashboard() {
    if (selectorPointer.load() == nullptr) return; // never started
    active.store(false);
    // the dashboard task would only wait on itself
    if (pros::c::task_get_current() == dashboardHandle.load()) return;
    // Already paused with the controller released, and the task's next
    // iteration will see active == false: nothing left to wait for. Read
    // after the store above (both sequentially consistent), so a repeated
    // call costs nothing.
    if (idle.load()) return;
    // The task finishes a frame in flight, then clears the controller lines it
    // wrote and acknowledges this request. Nothing is held while waiting, so
    // a caller deleted here (a competition task on a mode change) strands
    // nothing, and the timeout means a stuck task cannot hang the caller.
    const std::uint32_t request = pauseRequested.fetch_add(1) + 1;
    const std::uint32_t startMs = pros::millis();
    // signed difference, so the counter may wrap
    while (static_cast<std::int32_t>(pauseAcknowledged.load() - request) < 0 &&
           pros::millis() - startMs < kPauseTimeoutMs)
        pros::delay(kPausePollMs);
}

void resumeDashboard() {
    if (selectorPointer.load() != nullptr) active.store(true);
}

} // namespace odyssey

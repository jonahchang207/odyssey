#include <cmath>
#include <optional>
#include <vector>

#include "odyssey/odometry.hpp"
#include "odyssey/odommath.hpp"
#include "odyssey/util.hpp"
#include "pros/rtos.hpp"

// ----------------------------------------------------------------------------
// Arc-based odometry, as described in the 5225A "Introduction to Position
// Tracking" document and used (in spirit) by LemLib.
//
// Internal conventions (see docs/explanation/odometry-math.md):
//  - theta is in standard math radians: 0 = +x, counterclockwise positive
//  - vertical wheel offsets:   negative = left of center, positive = right
//  - horizontal wheel offsets: negative = behind center,  positive = in front
//
// Each 10ms tick:
//  1. read sensor deltas
//  2. find the heading change (IMU preferred, wheel difference as fallback)
//  3. remove the rotation component from each wheel delta to get the robot's
//     local translation, modeled as an arc chord
//  4. rotate the local translation into the field frame at the average
//     heading of the tick and accumulate
//
// The hardware-free math for steps 2-4 lives in odommath.cpp so it can be
// tested on a computer (tests/odometry_tests.cpp).
// ----------------------------------------------------------------------------

namespace odyssey {

static OdomSensors odomSensors = {nullptr, nullptr, nullptr, nullptr, nullptr};
// default pose: origin, facing compass 0 (+y), which is pi/2 in math radians
static Pose odomPose(0, 0, M_PI_2);
static std::uint32_t resetGeneration = 0;

/**
 * A tracking wheel's last good reading. Invalid until the first good read, and
 * again after any failed read. (The IMU has its own tracker, ImuHeading)
 */
struct Baseline {
        double value = 0;
        bool valid = false;
};

static Baseline vertical1Baseline;
static Baseline vertical2Baseline;
static Baseline horizontal1Baseline;
static Baseline horizontal2Baseline;
static ImuHeading imuHeading;

static pros::Task* trackingTask = nullptr;
static pros::Mutex poseMutex;

void setSensors(OdomSensors sensors) { odomSensors = sensors; }

Pose getPose(bool radians) {
    poseMutex.take(TIMEOUT_MAX);
    const Pose pose = odomPose;
    poseMutex.give();
    if (radians) return pose;
    return Pose(pose.x, pose.y, 90.0f - radToDeg(pose.theta));
}

OdometryState getOdometryState() {
    poseMutex.take(TIMEOUT_MAX);
    const OdometryState state{odomPose, resetGeneration};
    poseMutex.give();
    return state;
}

void setPose(Pose pose, bool radians) {
    const float theta = radians ? pose.theta : degToRad(90.0f - pose.theta);
    poseMutex.take(TIMEOUT_MAX);
    odomPose = Pose(pose.x, pose.y, theta);
    resetGeneration++;
    poseMutex.give();
}

/**
 * @brief Forget every baseline so the next update re-reads all sensors
 */
static void resetBaselines() {
    vertical1Baseline = {};
    vertical2Baseline = {};
    horizontal1Baseline = {};
    horizontal2Baseline = {};
    imuHeading.reset();
}

/**
 * @brief Read a tracking wheel's travel since the last tick
 *
 * A failed read (e.g. an unplugged sensor returning PROS_ERR) invalidates the
 * baseline, and the next good read only re-baselines: a sensor that loses
 * power restarts its count when it reconnects, so differencing across the gap
 * would produce a huge false jump.
 *
 * @return true if the wheel exists and produced a usable delta this tick
 */
static bool readWheel(TrackingWheel* wheel, Baseline& baseline, WheelDelta& delta) {
    if (wheel == nullptr) return false;
    const float distance = wheel->getDistanceTraveled();
    if (!std::isfinite(distance)) {
        baseline.valid = false;
        return false;
    }
    const bool usable = baseline.valid;
    delta = {static_cast<float>(distance - baseline.value), wheel->getOffset()};
    baseline = {distance, true};
    return usable;
}

void update() {
    // 1. read sensor deltas. A missing or failed wheel is left out this tick
    WheelDelta v1, v2, h1, h2;
    const bool hasV1 = readWheel(odomSensors.vertical1, vertical1Baseline, v1);
    const bool hasV2 = readWheel(odomSensors.vertical2, vertical2Baseline, v2);
    const bool hasH1 = readWheel(odomSensors.horizontal1, horizontal1Baseline, h1);
    const bool hasH2 = readWheel(odomSensors.horizontal2, horizontal2Baseline, h2);

    // 2. heading change. IMU is preferred; if it is missing or returns an
    // error this tick, fall back to the difference between parallel wheels
    float deltaTheta = 0;
    bool headingFound = false;
    if (odomSensors.imu) {
        // a brief read failure is bridged: the rotation it hid arrives with
        // the next good read. A long gap or an impossible jump means the IMU
        // rebooted, and only re-baselines (see ImuHeading)
        const std::optional<float> imuDelta =
            imuHeading.update(odomSensors.imu->get_rotation(), pros::millis());
        if (imuDelta) {
            deltaTheta = *imuDelta;
            headingFound = true;
        }
    }
    bool fromFallback = false;
    if (!headingFound && hasV1 && hasV2 && v1.offset != v2.offset) {
        deltaTheta = verticalPairHeading(v1, v2);
        headingFound = true;
        fromFallback = true;
    }
    if (!headingFound && hasH1 && hasH2 && h1.offset != h2.offset) {
        deltaTheta = horizontalPairHeading(h1, h2);
        headingFound = true;
        fromFallback = true;
    }
    // tell the IMU tracker how much heading the wheels supplied while it was
    // out, so the rotation it recovers later isn't counted twice
    if (fromFallback && odomSensors.imu) imuHeading.fallbackApplied(deltaTheta);
    // if no heading source exists at all, deltaTheta stays 0 and tracking is
    // translation-only

    // 3. local translation arcs. A wheel's reading includes the distance it
    // swept while the robot rotated, so remove the rotation component
    std::vector<float> forwardEstimates;
    if (hasV1) forwardEstimates.push_back(verticalArc(v1, deltaTheta));
    if (hasV2) forwardEstimates.push_back(verticalArc(v2, deltaTheta));
    const float forwardArc = avg(forwardEstimates);

    std::vector<float> rightwardEstimates;
    if (hasH1) rightwardEstimates.push_back(horizontalArc(h1, deltaTheta));
    if (hasH2) rightwardEstimates.push_back(horizontalArc(h2, deltaTheta));
    const float rightwardArc = avg(rightwardEstimates);

    // 4. convert the arcs to a chord, rotate it into the field frame at the
    // tick's average heading, and accumulate
    poseMutex.take(TIMEOUT_MAX);
    odomPose = integrateArc(odomPose, forwardArc, rightwardArc, deltaTheta);
    poseMutex.give();
}

void initOdometry() {
    resetBaselines();
    if (trackingTask == nullptr) {
        trackingTask = new pros::Task([]() {
            while (true) {
                update();
                pros::delay(10);
            }
        });
    }
}

} // namespace odyssey

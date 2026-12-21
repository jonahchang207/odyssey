#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "odyssey/odommath.hpp"

// Physics-based checks of the tracking math in src/odyssey/odommath.cpp.
// Ground truth comes from rigid-body kinematics, independent of the code
// under test: a wheel reads the robot's velocity at its mounting point,
//   vertical wheel at rightward offset s:   forward  velocity + s * omega
//   horizontal wheel at forward offset s:   rightward velocity - s * omega
// (omega counterclockwise positive, robot frame +x right, +y forward)

namespace {

constexpr double kPi = 3.14159265358979323846;
int failures = 0;

void check(bool condition, const std::string &name) {
    if (!condition) {
        std::cerr << "FAIL: " << name << '\n';
        failures++;
    }
}

void near(double actual, double expected, double tolerance, const std::string &name) {
    check(std::isfinite(actual) && std::fabs(actual - expected) <= tolerance,
          name + " (actual=" + std::to_string(actual) + ", expected=" + std::to_string(expected) +
              ")");
}

/** robot-frame velocity: rightward, forward (in/s) and CCW rotation (rad/s) */
struct Twist {
    double rightward = 0;
    double forward = 0;
    double omega = 0;
};

struct TruthPose {
    double x = 0;
    double y = 0;
    double theta = 0;
};

/** wheel mounting used by a simulated robot. Missing wheels are skipped */
struct Rig {
    bool useImu = true;
    int verticalCount = 1;
    double vertical[2] = {-1.25, 0};
    int horizontalCount = 1;
    double horizontal[2] = {-2.5, 0};
};

/**
 * Drive the robot through a twist profile for a duration with 10ms odometry
 * ticks, and return the worst position error between odometry and truth.
 * Truth is integrated with 100 substeps per tick.
 */
double simulate(const Rig &rig, const std::function<Twist(double)> &profile, double duration,
                TruthPose start, odyssey::Pose *finalPose = nullptr,
                TruthPose *finalTruth = nullptr) {
    const double tick = 0.01;
    const int substeps = 100;
    TruthPose truth = start;
    odyssey::Pose estimate(static_cast<float>(start.x), static_cast<float>(start.y),
                           static_cast<float>(start.theta));
    double worst = 0;

    for (double time = 0; time < duration - 1e-9; time += tick) {
        double vertical[2] = {0, 0};
        double horizontal[2] = {0, 0};
        double deltaTheta = 0;
        for (int i = 0; i < substeps; i++) {
            const double dt = tick / substeps;
            const Twist twist = profile(time + (i + 0.5) * dt);
            const double theta = truth.theta + twist.omega * dt / 2;
            truth.x += (twist.forward * std::cos(theta) + twist.rightward * std::sin(theta)) * dt;
            truth.y += (twist.forward * std::sin(theta) - twist.rightward * std::cos(theta)) * dt;
            truth.theta += twist.omega * dt;
            deltaTheta += twist.omega * dt;
            for (int w = 0; w < rig.verticalCount; w++)
                vertical[w] += (twist.forward + rig.vertical[w] * twist.omega) * dt;
            for (int w = 0; w < rig.horizontalCount; w++)
                horizontal[w] += (twist.rightward - rig.horizontal[w] * twist.omega) * dt;
        }

        odyssey::WheelDelta v[2];
        odyssey::WheelDelta h[2];
        for (int w = 0; w < 2; w++) {
            v[w] = {static_cast<float>(vertical[w]), static_cast<float>(rig.vertical[w])};
            h[w] = {static_cast<float>(horizontal[w]), static_cast<float>(rig.horizontal[w])};
        }

        float heading = static_cast<float>(deltaTheta);
        if (!rig.useImu) {
            if (rig.verticalCount == 2) heading = odyssey::verticalPairHeading(v[0], v[1]);
            else heading = odyssey::horizontalPairHeading(h[0], h[1]);
        }

        float forward = 0;
        for (int w = 0; w < rig.verticalCount; w++)
            forward += odyssey::verticalArc(v[w], heading) / rig.verticalCount;
        float rightward = 0;
        for (int w = 0; w < rig.horizontalCount; w++)
            rightward += odyssey::horizontalArc(h[w], heading) / rig.horizontalCount;

        estimate = odyssey::integrateArc(estimate, forward, rightward, heading);
        worst = std::fmax(worst, std::hypot(estimate.x - truth.x, estimate.y - truth.y));
    }
    if (finalPose != nullptr) *finalPose = estimate;
    if (finalTruth != nullptr) *finalTruth = truth;
    return worst;
}

const TruthPose kFacingUpfield{0, 0, kPi / 2};

void testSingleMotions() {
    const Rig rig;
    near(simulate(rig, [](double) { return Twist{0, 48, 0}; }, 1, kFacingUpfield), 0, 1e-3,
         "straight drive");
    near(simulate(rig, [](double) { return Twist{0, 0, 2 * kPi}; }, 1, kFacingUpfield), 0, 1e-3,
         "spin in place with offset wheels");
    near(simulate(rig, [](double) { return Twist{0, 0, -kPi / 2}; }, 1, kFacingUpfield), 0, 1e-3,
         "clockwise quarter turn with offset wheels");
    near(simulate(rig, [](double) { return Twist{24, 0, 0}; }, 1, kFacingUpfield), 0, 1e-3,
         "pure sideways slide");
}

void testCombinedMotions() {
    // driving and turning at the same time: the case that must not break
    const Rig rig;
    const double radius = 24;
    near(simulate(rig, [=](double) { return Twist{0, radius * kPi / 2, kPi / 2}; }, 1,
                  kFacingUpfield),
         0, 1e-3, "counterclockwise arc");
    near(simulate(rig, [=](double) { return Twist{0, radius * kPi / 2, -kPi / 2}; }, 1,
                  kFacingUpfield),
         0, 1e-3, "clockwise arc");
    near(simulate(rig, [](double) { return Twist{6, 50, 2.5}; }, 2, {10, -20, 0.3}), 0, 1e-3,
         "arc with sideways slip");
    near(simulate(rig, [](double) { return Twist{0, -40, -3}; }, 1.5, kFacingUpfield), 0, 1e-3,
         "reversing arc");

    // a swing turn pivots about the locked left side: forward = omega * half track
    near(simulate(rig, [](double) { return Twist{0, 5.75 * 3, -3}; }, 1, kFacingUpfield), 0,
         1e-3, "swing turn");

    // accelerating, curvature-changing motion: velocity varies inside a tick
    // so the arc model is approximate, but must stay tight at 100 Hz
    near(simulate(rig,
                  [](double t) {
                      return Twist{2 * std::sin(3 * t), 60 * t, 4 * std::sin(2 * t)};
                  },
                  2, kFacingUpfield),
         0, 0.02, "accelerating S-curve with slip");
}

void testWheelHeading() {
    Rig twoVertical;
    twoVertical.useImu = false;
    twoVertical.verticalCount = 2;
    twoVertical.vertical[0] = -5.5;
    twoVertical.vertical[1] = 5.5;
    near(simulate(twoVertical, [](double) { return Twist{3, 40, 2}; }, 1.5, kFacingUpfield), 0,
         1e-3, "heading from two vertical wheels while arcing");

    Rig twoHorizontal;
    twoHorizontal.useImu = false;
    twoHorizontal.horizontalCount = 2;
    twoHorizontal.horizontal[0] = -3;
    twoHorizontal.horizontal[1] = 4;
    near(simulate(twoHorizontal, [](double) { return Twist{3, 40, -2}; }, 1.5, kFacingUpfield),
         0, 1e-3, "heading from two horizontal wheels while arcing");
}

void testIntegrateArcClosedForm() {
    // one large tick of constant twist must equal the exact SE(2) solution
    const double forward = 30;
    const double rightward = -7;
    const double turn = 1.2;
    const double theta = 0.4;
    const odyssey::Pose result = odyssey::integrateArc(
        odyssey::Pose(1, 2, static_cast<float>(theta)), static_cast<float>(forward),
        static_cast<float>(rightward), static_cast<float>(turn));
    // integral of R(theta + turn * s) * (rightward, forward) ds over s in [0, 1]
    const double a = theta;
    const double b = theta + turn;
    const double expectedX = 1 + (forward * (std::sin(b) - std::sin(a)) +
                                  rightward * (std::cos(a) - std::cos(b))) /
                                     turn;
    const double expectedY = 2 + (forward * (std::cos(a) - std::cos(b)) -
                                  rightward * (std::sin(b) - std::sin(a))) /
                                     turn;
    near(result.x, expectedX, 1e-4, "closed-form arc x");
    near(result.y, expectedY, 1e-4, "closed-form arc y");
    near(result.theta, b, 1e-6, "closed-form arc heading");

    const odyssey::Pose tiny = odyssey::integrateArc(odyssey::Pose(0, 0, 0), 5, 0, 1e-9f);
    near(tiny.x, 5, 1e-6, "near-zero rotation is a straight line");
}

void testHalfTurnCalibration() {
    // docs/tutorials/tuning.md: after a 180 degree spin in place, an offset
    // error e = configured - true moves the pose 2e along the robot's starting
    // forward axis (horizontal wheel) or starting right axis (vertical wheel).
    // A full 360 degree spin hides the error completely.
    const double configuredHorizontal = -2.5;
    const double trueHorizontal = 0.5;
    // spin in place facing upfield; the wheel physically sits at the true
    // offset but odometry is told the configured one
    const auto spin = [&](double turn) {
        const double tick = 0.01;
        odyssey::Pose estimate(0, 0, static_cast<float>(kPi / 2));
        for (double time = 0; time < 1 - 1e-9; time += tick) {
            const double deltaTheta = turn * tick;
            const odyssey::WheelDelta h{static_cast<float>(-trueHorizontal * deltaTheta),
                                        static_cast<float>(configuredHorizontal)};
            estimate = odyssey::integrateArc(estimate, 0, odyssey::horizontalArc(h, deltaTheta),
                                             static_cast<float>(deltaTheta));
        }
        return estimate;
    };
    const odyssey::Pose half = spin(kPi);
    near(half.x, 0, 1e-3, "half turn: no shift across the forward axis");
    near(half.y, 2 * (configuredHorizontal - trueHorizontal), 1e-3,
         "half turn shift is twice the offset error");
    const odyssey::Pose full = spin(2 * kPi);
    near(std::hypot(full.x, full.y), 0, 1e-3, "full turn hides a wrong offset");

    // same for a vertical wheel: the shift lands on the starting right axis
    const double configuredVertical = -1.25;
    const double trueVertical = 1.0;
    for (const double turn : {kPi, -kPi}) {
        odyssey::Pose estimate(0, 0, static_cast<float>(kPi / 2));
        for (int i = 0; i < 100; i++) {
            const double deltaTheta = turn / 100;
            const odyssey::WheelDelta v{static_cast<float>(trueVertical * deltaTheta),
                                        static_cast<float>(configuredVertical)};
            estimate = odyssey::integrateArc(estimate, odyssey::verticalArc(v, deltaTheta), 0,
                                             static_cast<float>(deltaTheta));
        }
        near(estimate.x, 2 * (configuredVertical - trueVertical), 1e-3,
             "vertical half turn shift is twice the offset error, either direction");
        near(estimate.y, 0, 1e-3, "vertical half turn: no shift along the forward axis");
    }
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const float kNaNf = std::numeric_limits<float>::quiet_NaN();

void testMotorTravelDropout() {
    // three motors moving equally; one goes unreadable for 2 calls and comes
    // back with its encoder reset to 0. The total must equal the true travel
    odyssey::MotorTravel travel;
    double truth = 0;
    for (int tick = 0; tick < 12; tick++) {
        truth += 1.5;
        const float good = static_cast<float>(truth);
        std::vector<float> readings = {good, good, good};
        if (tick >= 4 && tick < 6) readings[1] = kNaNf;
        if (tick >= 6) readings[1] = static_cast<float>(truth - 6 * 1.5); // restarted at tick 6
        const float result = travel.update(readings);
        if (tick == 0) {
            near(result, truth, 1e-6, "first call counts from the tare");
            continue;
        }
        near(result, truth, 1e-4, "motor dropout does not move the total");
    }

    // the old behavior averaged absolute positions: losing one of three
    // motors at 18 in drops the average by a third of it
    const float oldBefore = (18.0f + 18.0f + 18.0f) / 3;
    const float oldAfter = (18.0f + 18.0f + 0.0f) / 3;
    near(oldAfter - oldBefore, -6, 1e-6, "(old behavior) the average of absolute positions jumps");
}

void testMotorTravelFullOutage() {
    odyssey::MotorTravel travel;
    travel.update({0, 0});
    near(travel.update({10, 10}), 10, 1e-6, "travel before the outage");
    for (int i = 0; i < 3; i++)
        check(std::isnan(travel.update({kNaNf, kNaNf})), "all motors unreadable returns NaN");
    // motors return with their counts restarted: the first call re-baselines
    near(travel.update({0, 0}), 10, 1e-6, "first call after the outage re-baselines");
    near(travel.update({4, 6}), 15, 1e-6, "continues from the last total after recovery");
}

void testMotorTravelUnitReversion() {
    // a motor that returns reporting 360x too large (default degree units)
    // is harmless while it only re-baselines, but if the scale changes
    // between its first and second good read the error leaks into the
    // average. This is why TrackingWheel skips a returning motor whose units
    // were lost, and fixes them before the baseline is taken
    odyssey::MotorTravel travel;
    travel.update({0, 0});
    near(travel.update({1, 1}), 1, 1e-6, "baseline travel");
    travel.update({1, kNaNf});
    near(travel.update({2, 360}), 2, 1e-6, "re-baselining ignores the wrong scale");
    near(travel.update({3, 361}), 3, 1e-6, "same-scale deltas average normally");
    near(travel.update({4, 2}), 3 + (1 + (2 - 361)) / 2.0, 1e-3,
         "a scale change after re-baseline does leak through");
}

void testMotorTravelWasReadable() {
    odyssey::MotorTravel travel;
    check(!travel.wasReadable(0), "nothing is readable before the first call");
    travel.update({0, kNaNf, 3});
    check(travel.wasReadable(0), "a finite motor was readable");
    check(!travel.wasReadable(1), "a NaN motor was not readable");
    check(travel.wasReadable(2), "another finite motor was readable");
    check(!travel.wasReadable(3), "an unknown index is not readable");
    travel.update({1, 1, kNaNf});
    check(travel.wasReadable(1), "a motor that returned is readable again");
    check(!travel.wasReadable(2), "a motor that dropped out is not readable");
    travel.update({1});
    check(!travel.wasReadable(1), "a motor past the end of a shrunk vector is not readable");
    travel.reset();
    check(!travel.wasReadable(0), "reset forgets which motors were readable");
}

void testMotorTravelResizeAndReset() {
    odyssey::MotorTravel travel;
    travel.update({0, 0});
    near(travel.update({2, 2}), 2, 1e-6, "two motors");
    // a third motor appears: it starts invalid, so it can't add a jump
    near(travel.update({3, 3, 500}), 3, 1e-6, "new motor re-baselines");
    near(travel.update({4, 4, 501}), 4, 1e-6, "new motor contributes afterwards");
    near(travel.update({5, 5}), 5, 1e-6, "vector shrinks");
    // growing again: the entry that was dropped starts invalid
    near(travel.update({6, 6, 9}), 6, 1e-6, "vector grows again");
    check(std::isnan(travel.update({})), "empty vector returns NaN");

    travel.reset();
    near(travel.update({100, 100}), 100, 1e-6, "reset clears the total and counts from the tare");
    near(travel.update({101, 101}), 101, 1e-6, "travel counts from the reset");
}

void testMotorTravelFirstCallAfterReset() {
    // a wheel polled late after reset() still reports the travel since the
    // tare, as the docs promise; the old code baselined the first call and
    // reported 0 after 24 in of driving
    odyssey::MotorTravel travel;
    travel.reset();
    near(travel.update({24, 24}), 24, 1e-6, "travel before the first poll counts");
    near(travel.update({25, 25}), 25, 1e-6, "and it continues from there");

    // a motor unreadable on that first call joins by re-baselining: its
    // travel since the tare is already in the total through the others
    travel.reset();
    near(travel.update({10, kNaNf}), 10, 1e-6, "one motor readable at the first call");
    near(travel.update({11, 11}), 11, 1e-6, "the other joins without adding its whole travel");
    near(travel.update({12, 12}), 12, 1e-6, "then both count");

    // nothing readable at all: the first call that reads still counts from 0
    travel.reset();
    check(std::isnan(travel.update({kNaNf, kNaNf})), "nothing readable is NaN");
    near(travel.update({5, 5}), 5, 1e-6, "the first readable call counts from the tare");
}

/** feeds an ImuHeading a constant turn rate, optionally failing reads */
struct ImuRun {
        odyssey::ImuHeading tracker;
        double reading = 0;  // cumulative clockwise degrees
        double truthRad = 0; // true math-radian rotation since the first good read
        double summed = 0;   // math radians returned by the tracker
        std::uint32_t timeMs = 0;
        bool baselined = false;

        std::optional<float> tick(double degPerSecCw, bool fail) {
            timeMs += 10;
            reading += degPerSecCw * 10 / 1000.0;
            if (baselined) truthRad += -degPerSecCw * 10 / 1000.0 * kPi / 180;
            const std::optional<float> result =
                tracker.update(fail ? std::numeric_limits<double>::infinity() : reading, timeMs);
            if (result) summed += *result;
            else if (!fail) baselined = true;
            return result;
        }
};

void testImuHeadingShortGap() {
    ImuRun run;
    for (int i = 0; i < 10; i++) run.tick(600, false);
    for (int i = 0; i < 10; i++) run.tick(600, i == 3);
    near(run.summed, run.truthRad, 1e-5, "one failed read loses no rotation");
}

void testImuHeadingLongGap() {
    ImuRun run;
    for (int i = 0; i < 5; i++) run.tick(90, false);
    for (int i = 0; i < 20; i++) run.tick(90, true); // 200 ms
    const double before = run.summed;
    run.reading = 0; // the IMU rebooted and restarts at 0
    check(!run.tick(0, false).has_value(), "first good read after a long gap re-baselines");
    near(run.summed, before, 0, "no jump across a long gap");
    run.truthRad = 0;
    run.summed = 0;
    for (int i = 0; i < 5; i++) run.tick(90, false);
    near(run.summed, run.truthRad, 1e-5, "tracking resumes after the re-baseline");
}

void testImuHeadingResetDuringShortGap() {
    ImuRun run;
    for (int i = 0; i < 40; i++) run.tick(1000, false); // 400 degrees
    const double before = run.summed;
    run.tick(0, true);
    run.reading = 0; // reset to 0 during a short gap
    check(!run.tick(0, false).has_value(), "reset to zero in a short gap re-baselines");
    near(run.summed, before, 0, "no spin from the reset");
}

void testImuHeadingFallbackSubtracted() {
    // while a read fails the caller applies a wheel-pair heading; when the
    // IMU returns, the recovered rotation must not count it twice
    odyssey::ImuHeading tracker;
    tracker.update(0, 0);
    double applied = 0;
    double reading = 0;
    for (std::uint32_t ms = 10; ms <= 30; ms += 10) {
        reading += 6; // 6 degrees clockwise per tick
        if (ms < 30) {
            check(!tracker.update(kNaN, ms).has_value(), "failed read has no heading");
            const float fallback = static_cast<float>(-6 * kPi / 180) * 0.9f; // wheels read 10% low
            tracker.fallbackApplied(fallback);
            applied += fallback;
        } else {
            const std::optional<float> delta = tracker.update(reading, ms);
            check(delta.has_value(), "short gap is bridged");
            if (delta) applied += *delta;
        }
    }
    near(applied, -18 * kPi / 180, 1e-5, "fallback plus recovered rotation equals the truth");
}

void testImuHeadingFallbackAfterRebaseline() {
    odyssey::ImuHeading tracker;
    check(!tracker.update(0, 0).has_value(), "first read baselines");
    tracker.fallbackApplied(0.5f); // nothing failing yet: ignored
    check(!tracker.update(kNaN, 10).has_value(), "failed read");
    // a long gap, then a re-baseline tick where the caller also applied a
    // fallback; that heading happened before the new baseline
    check(!tracker.update(7, 500).has_value(), "long gap re-baselines");
    tracker.fallbackApplied(0.25f);
    const std::optional<float> next = tracker.update(8, 510);
    check(next.has_value(), "tracking continues");
    near(next.value_or(0), -1 * kPi / 180, 1e-6, "stale fallback is ignored");
}

void testImuHeadingImplausibleJump() {
    odyssey::ImuHeading tracker;
    tracker.update(0, 0);
    near(tracker.update(5, 10).value_or(99), -5 * kPi / 180, 1e-6, "normal tick");
    check(!tracker.update(120, 20).has_value(), "jump faster than the sensor can measure");
    near(tracker.update(125, 30).value_or(99), -5 * kPi / 180, 1e-6, "baseline is the jump");
}

/**
 * Spins a quantized IMU at a constant rate. The IMU produces a new sample on
 * its own 10 ms clock, so the reading only changes at sample instants and
 * one odometry tick can span two samples. Ticks alternate between the given
 * lengths. Returns the number of ticks that did not return a heading change
 * (after the first), and the summed heading against the truth.
 */
struct QuantizedSpin {
        int rebaselines = 0;
        double summed = 0;   // math radians returned by the tracker
        double truthRad = 0; // math radians between the first and last sample
};

QuantizedSpin spinQuantized(odyssey::ImuHeading tracker, double degPerSecCw,
                            const std::vector<std::uint32_t>& tickLengthsMs, int ticks) {
    QuantizedSpin out;
    std::uint32_t timeMs = 9;
    double firstReading = 0, lastReading = 0;
    for (int i = 0; i < ticks; i++) {
        timeMs += tickLengthsMs[i % tickLengthsMs.size()];
        lastReading = degPerSecCw * (timeMs / 10 * 10) / 1000.0;
        if (i == 0) firstReading = lastReading;
        const std::optional<float> result = tracker.update(lastReading, timeMs);
        if (result) out.summed += *result;
        else if (i > 0) out.rebaselines++;
    }
    out.truthRad = -(lastReading - firstReading) * kPi / 180;
    return out;
}

void testImuHeadingSampleClockJitter() {
    // 650 deg/s, ticks of 9 and 11 ms against a 10 ms IMU clock: an 11 ms
    // tick can hold two samples (13 deg) while 1000 * 0.011 + 1 allows 12
    QuantizedSpin spin = spinQuantized(odyssey::ImuHeading(), 650, {11, 9}, 400);
    check(spin.rebaselines == 0, "fast spin with sample clock jitter never re-baselines");
    near(spin.summed, spin.truthRad, 1e-3, "fast spin keeps every degree of rotation");

    // full scale with more jitter
    spin = spinQuantized(odyssey::ImuHeading(), 1000, {8, 12, 9, 11}, 400);
    check(spin.rebaselines == 0, "full-scale spin with jittered ticks never re-baselines");
    near(spin.summed, spin.truthRad, 1e-3, "full-scale spin keeps every degree");
}

void testImuHeadingResetStillCaught() {
    // the sample allowance must not let a real reset through
    odyssey::ImuHeading tracker;
    double reading = 0;
    std::uint32_t timeMs = 0;
    tracker.update(reading, timeMs);
    for (int i = 0; i < 40; i++) {
        reading += 10; // 400 degrees at 1000 deg/s
        timeMs += 10;
        check(tracker.update(reading, timeMs).has_value(), "accumulating without a reset");
    }
    timeMs += 10;
    check(!tracker.update(0, timeMs).has_value(), "reset from 400 degrees to 0 is caught");
    timeMs += 10;
    near(tracker.update(5, timeMs).value_or(99), -5 * kPi / 180, 1e-6, "tracking resumes");
}

void testImuHeadingTimeWrap() {
    odyssey::ImuHeading tracker;
    const std::uint32_t start = 0xFFFFFFF0u;
    tracker.update(0, start);
    near(tracker.update(5, start + 10).value_or(99), -5 * kPi / 180, 1e-6, "before the wrap");
    near(tracker.update(10, start + 20).value_or(99), -5 * kPi / 180, 1e-6, "across the wrap");
    // a failure across the wrap is still a short gap
    tracker.update(kNaN, start + 30);
    near(tracker.update(20, start + 40).value_or(99), -10 * kPi / 180, 1e-6,
         "short gap across the wrap is bridged");
}

/**
 * End to end through the sequence update() runs: truth integrated with 100
 * substeps per tick, IMU readings as cumulative clockwise degrees, and
 * deltaTheta = 0 on a tick where the IMU can't supply a heading (no wheel
 * pair here). With bridging false the old re-baseline-on-failure behavior is
 * simulated instead.
 */
odyssey::Pose simulateImuDropout(int failFirst, int failCount, bool bridging, TruthPose *truthOut) {
    const Rig rig; // one vertical (-1.25), one horizontal (-2.5)
    const double tick = 0.01;
    const int substeps = 100;
    const double forwardSpeed = 50;
    const double omega = 10;
    TruthPose truth = kFacingUpfield;
    odyssey::Pose estimate(0, 0, static_cast<float>(kPi / 2));
    odyssey::ImuHeading tracker;
    // both trackers have a baseline from before the first tick, as they would
    // after the robot sat still during calibration
    bool oldValid = true;
    double oldBaseline = 0;
    tracker.update(0, 0);

    for (int step = 0; step < 100; step++) {
        double vertical = 0;
        double horizontal = 0;
        for (int i = 0; i < substeps; i++) {
            const double dt = tick / substeps;
            const double theta = truth.theta + omega * dt / 2;
            truth.x += forwardSpeed * std::cos(theta) * dt;
            truth.y += forwardSpeed * std::sin(theta) * dt;
            truth.theta += omega * dt;
            vertical += (forwardSpeed + rig.vertical[0] * omega) * dt;
            horizontal += (-rig.horizontal[0] * omega) * dt;
        }
        const double imuCw = -(truth.theta - kPi / 2) * 180 / kPi;
        const bool failed = step >= failFirst && step < failFirst + failCount;
        const double reading = failed ? std::numeric_limits<double>::infinity() : imuCw;

        float deltaTheta = 0;
        if (bridging) {
            const std::optional<float> heading =
                tracker.update(reading, static_cast<std::uint32_t>((step + 1) * 10));
            if (heading) deltaTheta = *heading;
        } else if (std::isfinite(reading)) {
            if (oldValid) deltaTheta = -static_cast<float>((reading - oldBaseline) * kPi / 180);
            oldBaseline = reading;
            oldValid = true;
        } else {
            oldValid = false;
        }

        const odyssey::WheelDelta v{static_cast<float>(vertical),
                                    static_cast<float>(rig.vertical[0])};
        const odyssey::WheelDelta h{static_cast<float>(horizontal),
                                    static_cast<float>(rig.horizontal[0])};
        estimate = odyssey::integrateArc(estimate, odyssey::verticalArc(v, deltaTheta),
                                         odyssey::horizontalArc(h, deltaTheta), deltaTheta);
    }
    *truthOut = truth;
    return estimate;
}

void testImuDropoutEndToEnd() {
    // the heading is recovered exactly however long the (bridged) gap. The
    // position keeps a small residual that grows with the gap: the failed
    // ticks' translation is applied at a heading that hasn't caught up yet,
    // about forward speed * omega * tick^2 * n^2 / 2 for n failed ticks
    const double positionTolerance[] = {0, 0.05, 0, 0.3};
    for (const int failCount : {1, 3}) {
        TruthPose truth;
        const std::string label = std::to_string(failCount) + " dropped tick(s)";
        const odyssey::Pose bridged = simulateImuDropout(40, failCount, true, &truth);
        near(std::hypot(bridged.x - truth.x, bridged.y - truth.y), 0,
             positionTolerance[failCount], "position error after " + label);
        near(bridged.theta, truth.theta, 1e-3, "heading error after " + label);

        // the old behavior threw the rotation away: the heading stays wrong
        const odyssey::Pose old = simulateImuDropout(40, failCount, false, &truth);
        const double oldHeadingError = std::fabs(old.theta - truth.theta);
        std::cout << "  old re-baseline behavior, " << label << ": position error "
                  << std::hypot(old.x - truth.x, old.y - truth.y) << " in, heading error "
                  << oldHeadingError << " rad\n";
        check(oldHeadingError > 0.1, "the old behavior really lost rotation (" + label + ")");
    }
}

} // namespace

int main() {
    testSingleMotions();
    testCombinedMotions();
    testWheelHeading();
    testIntegrateArcClosedForm();
    testHalfTurnCalibration();
    testMotorTravelDropout();
    testMotorTravelFullOutage();
    testMotorTravelUnitReversion();
    testMotorTravelResizeAndReset();
    testMotorTravelWasReadable();
    testMotorTravelFirstCallAfterReset();
    testImuHeadingShortGap();
    testImuHeadingLongGap();
    testImuHeadingResetDuringShortGap();
    testImuHeadingFallbackSubtracted();
    testImuHeadingFallbackAfterRebaseline();
    testImuHeadingImplausibleJump();
    testImuHeadingTimeWrap();
    testImuHeadingSampleClockJitter();
    testImuHeadingResetStillCaught();
    testImuDropoutEndToEnd();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All odometry tests passed\n";
    return EXIT_SUCCESS;
}

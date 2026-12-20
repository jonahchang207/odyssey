#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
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
            near(result, 0, 1e-6, "first call baselines at zero");
            continue;
        }
        near(result, truth - 1.5, 1e-4, "motor dropout does not move the total");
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
    // average. This is why TrackingWheel discards a returning motor's first
    // tick and fixes its units before the baseline is taken
    odyssey::MotorTravel travel;
    travel.update({0, 0});
    near(travel.update({1, 1}), 1, 1e-6, "baseline travel");
    travel.update({1, kNaNf});
    near(travel.update({2, 360}), 2, 1e-6, "re-baselining ignores the wrong scale");
    near(travel.update({3, 361}), 3, 1e-6, "same-scale deltas average normally");
    near(travel.update({4, 2}), 3 + (1 + (2 - 361)) / 2.0, 1e-3,
         "a scale change after re-baseline does leak through");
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
    near(travel.update({100, 100}), 0, 1e-6, "reset clears the total and baselines");
    near(travel.update({101, 101}), 1, 1e-6, "travel counts from the reset");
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

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All odometry tests passed\n";
    return EXIT_SUCCESS;
}

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "odyssey/ekf.hpp"

namespace {

constexpr float kPi = 3.14159265358979323846f;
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

using odyssey::Pose;
using namespace odyssey::mcl;
namespace ekf = odyssey::ekf;

const FieldModel kField = FieldModel::rectangle(-70.2f, 70.2f, -70.2f, 70.2f);

/** four sensors facing front, right, back, left, mounted off center */
std::vector<SensorModel> fourSensors() {
    std::vector<SensorModel> sensors(4);
    sensors[0].offsetX = 1.5f;
    sensors[0].offsetY = 6;
    sensors[0].yaw = 0;
    sensors[1].offsetX = 6;
    sensors[1].offsetY = -1;
    sensors[1].yaw = -kPi / 2;
    sensors[2].offsetX = -2;
    sensors[2].offsetY = -6;
    sensors[2].yaw = kPi;
    sensors[3].offsetX = -6;
    sensors[3].offsetY = 2;
    sensors[3].yaw = kPi / 2;
    return sensors;
}

/** perfect readings of every sensor from a true pose, plus optional noise */
std::vector<Observation> readingsAt(const Pose &truth, const std::vector<SensorModel> &sensors,
                                    std::mt19937 *random = nullptr, float sigma = 0) {
    std::vector<Observation> readings;
    for (std::size_t i = 0; i < sensors.size(); i++) {
        float range = expectedRange(truth, sensors[i], kField);
        if (random != nullptr) {
            std::normal_distribution<float> noise(0, sigma);
            range += noise(*random);
        }
        if (range > sensors[i].maximumRange)
            range = std::numeric_limits<float>::quiet_NaN(); // the V5 reports no object
        readings.push_back({i, range, 63});
    }
    return readings;
}

Pose compose(const Pose &pose, const OdometryDelta &delta) {
    return Pose(pose.x + delta.forward * std::cos(pose.theta) + delta.rightward * std::sin(pose.theta),
                pose.y + delta.forward * std::sin(pose.theta) - delta.rightward * std::cos(pose.theta),
                wrapAngle(pose.theta + delta.theta));
}

void testJacobian() {
    // analytic derivatives against central differences of the raycast
    const std::vector<SensorModel> sensors = fourSensors();
    const Pose poses[] = {Pose(0, 0, 0.3f), Pose(20, -35, 1.9f), Pose(-40, 25, -2.6f),
                          Pose(55, 50, 0.8f), Pose(-10, -60, 4.0f)};
    int compared = 0;
    for (const Pose &pose : poses) {
        for (const SensorModel &sensor : sensors) {
            const ekf::RangeModel model = ekf::linearizeRange(pose, sensor, kField);
            if (!std::isfinite(model.hit.range) || model.distanceToSegmentEnd < 2 ||
                model.cosIncidence < 0.3f)
                continue;
            const float steps[3] = {0.01f, 0.01f, 0.001f};
            for (int axis = 0; axis < 3; axis++) {
                Pose plus = pose;
                Pose minus = pose;
                (axis == 0 ? plus.x : axis == 1 ? plus.y : plus.theta) += steps[axis];
                (axis == 0 ? minus.x : axis == 1 ? minus.y : minus.theta) -= steps[axis];
                const double numeric = (expectedRange(plus, sensor, kField) -
                                        expectedRange(minus, sensor, kField)) /
                                       (2.0 * steps[axis]);
                near(model.jacobian[axis], numeric, 0.02 + 0.01 * std::fabs(numeric),
                     "jacobian axis " + std::to_string(axis));
            }
            compared++;
        }
    }
    check(compared >= 12, "jacobian compared across enough poses and sensors");

    SensorModel forward;
    const ekf::RangeModel straight = ekf::linearizeRange(Pose(0, 0, 0), forward, kField);
    near(straight.jacobian[0], -1, 1e-6, "moving toward a wall shortens the range 1:1");
    near(straight.jacobian[1], 0, 1e-6, "sliding along a wall leaves the range alone");
    near(straight.cosIncidence, 1, 1e-6, "head-on incidence");
    near(straight.distanceToSegmentEnd, 70.2, 1e-3, "hit at the middle of the wall");
}

void testPrediction() {
    ekf::Config config;
    config.motionNoise = {0, 0, 0, 0};
    config.positionRandomWalk = 0;
    config.headingRandomWalk = 0;
    ekf::Filter filter(config, kField, {});
    const Pose before(-3, 5, 0.3f);
    const Pose after(4.5f, 9.25f, 1.45f);
    filter.initialize(before);
    filter.step(deltaBetween(before, after), {}, 0.05f);
    near(filter.pose().x, after.x, 1e-4, "prediction composes a combined turn and drive (x)");
    near(filter.pose().y, after.y, 1e-4, "prediction composes a combined turn and drive (y)");
    near(filter.pose().theta, after.theta, 1e-5, "prediction composes heading");

    // heading uncertainty swings the displacement: driving 48" along +x with
    // heading sigma s adds about (48 s)^2 of variance across the motion
    ekf::Config swing;
    swing.motionNoise = {0, 0, 0, 0};
    swing.positionRandomWalk = 0;
    swing.headingRandomWalk = 0;
    swing.initialSigmaX = swing.initialSigmaY = 0.1f;
    swing.initialSigmaTheta = 0.05f;
    ekf::Filter swinging(swing, kField, {});
    swinging.initialize(Pose(0, 0, 0));
    swinging.step({48, 0, 0}, {}, 0.5f);
    near(swinging.covariance()[0][0], 0.01, 1e-6, "no growth along the motion");
    near(swinging.covariance()[1][1], 0.01 + std::pow(48 * 0.05, 2), 1e-4,
         "heading uncertainty grows across the motion");

    ekf::Filter walking(ekf::Config{}, kField, {});
    walking.initialize(Pose());
    const double before0 = walking.covariance()[0][0];
    walking.step({}, {}, 2.0f);
    near(walking.covariance()[0][0] - before0, 0.2 * 0.2 * 2.0, 1e-6,
         "random walk grows uncertainty while stopped");
}

void testConvergence() {
    const std::vector<SensorModel> sensors = fourSensors();
    // near the middle every wall is inside the sensors' 78 in range
    const Pose truth(5, -8, kPi / 2 + 0.2f);
    ekf::Config config;
    config.initialSigmaX = config.initialSigmaY = 3;
    ekf::Filter filter(config, kField, sensors);
    filter.initialize(Pose(truth.x + 2, truth.y - 1.5f, truth.theta));
    ekf::StepStatus status;
    for (int i = 0; i < 100; i++)
        status = filter.step({}, readingsAt(truth, sensors), 0.05f);
    check(status.fusedCount == 4, "all four walls fused");
    near(filter.pose().x, truth.x, 0.05, "converges in x from a 2.5 in start error");
    near(filter.pose().y, truth.y, 0.05, "converges in y");
    near(filter.pose().theta, truth.theta, 1e-6, "heading left to odometry by default");
    check(std::sqrt(status.estimate.varianceX) < 0.5 && std::sqrt(status.estimate.varianceY) < 0.5,
          "uncertainty shrinks after fusing");
    check(status.measurementQuality > 0.95f, "consistent readings report high quality");
}

void testTracksThroughOdometryDrift() {
    // 20 s of loops near the middle at ~20-26 in/s. Odometry over-reports
    // distance by 3%, misses a steady sideways slip (no horizontal wheel), and
    // never sees a slow shove across the field from another robot; the
    // filter must hold position while raw odometry drifts away
    const std::vector<SensorModel> sensors = fourSensors();
    std::mt19937 random(7);
    ekf::Filter filter(ekf::Config{}, kField, sensors);
    Pose truth(0, -20, 0);
    Pose odometry = truth;
    filter.initialize(truth);
    double worst = 0;
    double squaredError = 0;
    double worstOdometry = 0;
    for (int i = 0; i < 400; i++) {
        const double t = i * 0.05;
        const OdometryDelta actual{static_cast<float>(1.15 + 0.15 * std::sin(t)), 0.03f,
                                   static_cast<float>(0.05 + 0.02 * std::sin(0.3 * t))};
        const OdometryDelta measured{actual.forward * 1.03f, 0, actual.theta};
        truth = compose(truth, actual);
        truth.x += 0.04f; // the shove: 0.8 in/s in field +x
        odometry = compose(odometry, measured);
        filter.step(measured, readingsAt(truth, sensors, &random, 0.4f), 0.05f);
        const double error = std::hypot(filter.pose().x - truth.x, filter.pose().y - truth.y);
        worst = std::fmax(worst, error);
        squaredError += error * error;
        worstOdometry = std::fmax(worstOdometry, std::hypot(odometry.x - truth.x, odometry.y - truth.y));
    }
    check(std::fabs(truth.x) < 60 && std::fabs(truth.y) < 60, "path stays on the field");
    // measured with the default tuning: odometry ~15.8 in, filter worst
    // ~2.45 in (with only two walls in view), rms ~1.5 in
    check(worstOdometry > 12, "odometry alone drifts (worst " + std::to_string(worstOdometry) +
                                  " in)");
    check(worst < 3.0, "filter stays within 3 in throughout (worst " + std::to_string(worst) +
                           " in)");
    check(std::sqrt(squaredError / 400) < 2.0,
          "filter rms error under 2 in (rms " + std::to_string(std::sqrt(squaredError / 400)) +
              " in)");
}

void testGates() {
    const std::vector<SensorModel> sensors = fourSensors();
    // facing the top wall from 19 in away; the back wall is out of range
    const Pose truth(0, 45, kPi / 2);
    ekf::Filter filter(ekf::Config{}, kField, sensors);
    filter.initialize(truth);

    // a robot parks 10" in front of the front sensor
    std::vector<Observation> readings = readingsAt(truth, sensors);
    readings[0].range = 10;
    ekf::StepStatus status = filter.step({}, readings, 0.05f);
    check(filter.observationResults()[0].rejection == ObservationRejection::RESIDUAL_GATE,
          "obstacle reading rejected");
    check(status.fusedCount == 2, "side walls still fused");
    near(filter.pose().x, truth.x, 0.01, "obstacle does not move the estimate (x)");
    near(filter.pose().y, truth.y, 0.01, "obstacle does not move the estimate (y)");

    // 4 in off a 19 in range is about 4 sigma: gated, though it is under the
    // absolute residual limit
    readings = readingsAt(truth, sensors);
    readings[0].range += 4;
    filter.step({}, readings, 0.05f);
    check(filter.observationResults()[0].rejection == ObservationRejection::RESIDUAL_GATE,
          "statistically inconsistent reading rejected");

    readings[1].range = std::numeric_limits<float>::quiet_NaN();
    readings[3].confidence = 3;
    filter.step({}, readings, 0.05f);
    check(filter.observationResults()[1].rejection == ObservationRejection::NONFINITE,
          "no-object reading rejected before the map");
    check(filter.observationResults()[3].rejection == ObservationRejection::LOW_CONFIDENCE,
          "low confidence reading rejected");

    // 50 degrees off the right wall's normal, 31 in away
    SensorModel angled;
    angled.yaw = 50 * kPi / 180;
    const Pose nearRightWall(50, 0, 0);
    ekf::Filter oblique(ekf::Config{}, kField, {angled});
    oblique.initialize(nearRightWall);
    oblique.step({}, {{0, static_cast<float>(expectedRange(nearRightWall, angled, kField)), 63}},
                 0.05f);
    check(oblique.observationResults()[0].rejection == ObservationRejection::OBLIQUE_INCIDENCE,
          "oblique ray rejected");

    // a ray landing 1" from a corner
    SensorModel forward;
    ekf::Filter corner(ekf::Config{}, kField, {forward});
    const Pose nearCorner(0, 69.2f, 0);
    corner.initialize(nearCorner);
    corner.step({}, {{0, static_cast<float>(expectedRange(nearCorner, forward, kField)), 63}},
                0.05f);
    check(corner.observationResults()[0].rejection == ObservationRejection::NEAR_CORNER,
          "ray near a corner rejected");

    // a wall beyond the sensor's range
    SensorModel shortRange;
    shortRange.maximumRange = 30;
    ekf::Filter far(ekf::Config{}, kField, {shortRange});
    far.initialize(Pose(0, 0, 0));
    far.step({}, {{0, 25, 63}}, 0.05f);
    check(far.observationResults()[0].rejection == ObservationRejection::EXPECTED_OUT_OF_RANGE,
          "wall beyond sensor range rejected");
}

void testHeading() {
    // two forward sensors 10" apart on the same wall make heading observable
    std::vector<SensorModel> pair(2);
    pair[0].offsetX = -5;
    pair[1].offsetX = 5;
    const Pose truth(0, 55, kPi / 2);
    const Pose wrongHeading(0, 55, kPi / 2 + 0.05f);

    ekf::Config fixedConfig;
    fixedConfig.initialSigmaTheta = 0.08f;
    ekf::Filter fixed(fixedConfig, kField, pair);
    fixed.initialize(wrongHeading);
    for (int i = 0; i < 30; i++)
        fixed.step({}, readingsAt(truth, pair), 0.05f);
    near(fixed.pose().theta, wrongHeading.theta, 1e-6, "correctHeading off keeps odometry heading");

    ekf::Config correctingConfig = fixedConfig;
    correctingConfig.correctHeading = true;
    ekf::Filter correcting(correctingConfig, kField, pair);
    correcting.initialize(wrongHeading);
    for (int i = 0; i < 60; i++)
        correcting.step({}, readingsAt(truth, pair), 0.05f);
    near(correcting.pose().theta, truth.theta, 0.005, "correctHeading on fixes a 3 degree error");
}

void testLatencyNoise() {
    // the same innovation moves the estimate less while driving at the wall
    SensorModel forward;
    const Pose start(50, 0, 0);
    const auto correctionWhile = [&](float speed) {
        ekf::Filter filter(ekf::Config{}, kField, {forward});
        filter.initialize(start);
        const float dt = 0.05f;
        const OdometryDelta delta{speed * dt, 0, 0};
        const Pose predicted = compose(start, delta);
        const float reading = static_cast<float>(expectedRange(predicted, forward, kField)) - 1;
        filter.step(delta, {{0, reading, 63}}, dt);
        return std::fabs(filter.pose().x - predicted.x);
    };
    const double stopped = correctionWhile(0);
    const double driving = correctionWhile(60);
    check(stopped > 0.2, "a stopped robot takes a real correction");
    check(driving < 0.6 * stopped, "a fast-moving robot trusts the stale range less");
}

void testCovarianceHealth() {
    const std::vector<SensorModel> sensors = fourSensors();
    std::mt19937 random(11);
    ekf::Config config;
    config.correctHeading = true;
    ekf::Filter filter(config, kField, sensors);
    Pose truth(30, 10, 2.0f);
    filter.initialize(truth);
    bool healthy = true;
    for (int i = 0; i < 1000; i++) {
        const OdometryDelta delta{2.0f * std::sin(0.01f * i), 0.1f, 0.05f};
        truth = compose(truth, delta);
        if (std::fabs(truth.x) > 55 || std::fabs(truth.y) > 55)
            truth = Pose(0, 0, truth.theta);
        const ekf::StepStatus status =
            filter.step(delta, readingsAt(truth, sensors, &random, 1.0f), 0.02f);
        const ekf::Covariance &p = filter.covariance();
        const double minor = p[0][0] * p[1][1] - p[0][1] * p[1][0];
        const double determinant = p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1]) -
                                   p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0]) +
                                   p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]);
        healthy = healthy && status.finite && p[0][1] == p[1][0] && p[0][2] == p[2][0] &&
                  p[1][2] == p[2][1] && p[0][0] > 0 && minor > 0 && determinant > 0;
    }
    check(healthy, "covariance stays finite, symmetric, and positive definite");

    ekf::Filter guarded(ekf::Config{}, kField, sensors);
    guarded.initialize(Pose(1, 2, 0.5f));
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const ekf::StepStatus status = guarded.step({nan, 0, 0}, {}, 0.05f);
    check(status.finite, "a non-finite odometry delta is skipped");
    near(guarded.pose().x, 1, 1e-6, "skipped delta leaves the pose alone");
}

void testRecovery() {
    // a precise sensor model makes the gate tight enough that a collision
    // knocks the estimate outside it
    const std::vector<SensorModel> sensors = fourSensors();
    ekf::Config config;
    config.rangeSigmaFraction = 0.005f;
    config.rangeSigmaMinimum = 0.3f;
    const Pose start(0, 0, kPi / 2);
    const auto settled = [&]() {
        ekf::Filter filter(config, kField, sensors);
        filter.initialize(start);
        for (int i = 0; i < 40; i++)
            filter.step({}, readingsAt(start, sensors), 0.05f);
        return filter;
    };

    // a collision shoves the robot 4 in toward the right wall: the right
    // sensor reads short, the left reads long
    ekf::Filter bumped = settled();
    const Pose shoved(4, 0, kPi / 2);
    bool reacquired = false;
    for (int i = 0; i < 60; i++)
        reacquired = bumped.step({}, readingsAt(shoved, sensors), 0.05f).reacquiring || reacquired;
    check(reacquired, "opposing gated readings trigger re-acquisition");
    near(bumped.pose().x, shoved.x, 0.3, "re-acquires the shoved position");

    // an obstacle only shortens a reading: never a reason to re-acquire
    ekf::Filter blocked = settled();
    bool falseAlarm = false;
    for (int i = 0; i < 100; i++) {
        std::vector<Observation> readings = readingsAt(start, sensors);
        readings[1].range -= 6;
        falseAlarm = blocked.step({}, readings, 0.05f).reacquiring || falseAlarm;
    }
    check(!falseAlarm, "an obstacle does not trigger re-acquisition");
    near(blocked.pose().x, start.x, 0.05, "an obstacle does not move the estimate");

    // one sensor reading long while the other walls agree (someone standing
    // just outside the field) stays gated too
    ekf::Filter lone = settled();
    for (int i = 0; i < 100; i++) {
        std::vector<Observation> readings = readingsAt(start, sensors);
        readings[3].range += 6;
        falseAlarm = lone.step({}, readings, 0.05f).reacquiring || falseAlarm;
    }
    check(!falseAlarm, "a lone long reading does not trigger re-acquisition");
    near(lone.pose().x, start.x, 0.05, "a lone long reading does not move the estimate");
}

} // namespace

int main() {
    testJacobian();
    testPrediction();
    testConvergence();
    testTracksThroughOdometryDrift();
    testGates();
    testHeading();
    testLatencyNoise();
    testRecovery();
    testCovarianceHealth();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All EKF tests passed\n";
    return EXIT_SUCCESS;
}

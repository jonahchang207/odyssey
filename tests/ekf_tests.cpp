#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <random>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "odyssey/ekf.hpp"

// counts heap allocations while set, to check that a step never allocates
bool countAllocations = false;
long allocationCount = 0;

void *operator new(std::size_t size) {
    if (countAllocations)
        allocationCount++;
    void *memory = std::malloc(size == 0 ? 1 : size);
    if (memory == nullptr)
        throw std::bad_alloc();
    return memory;
}
void operator delete(void *memory) noexcept { std::free(memory); }
void operator delete(void *memory, std::size_t) noexcept { std::free(memory); }

namespace {

// Compile-time guard: every degree-valued field carries a Degrees suffix.
template <class T, class = void>
struct hasInitialSigma : std::false_type {};
template <class T>
struct hasInitialSigma<T, std::void_t<decltype(std::declval<T &>().initialSigmaTheta)>> : std::true_type {};
template <class T, class = void>
struct hasInitialSigmaDegrees : std::false_type {};
template <class T>
struct hasInitialSigmaDegrees<T, std::void_t<decltype(std::declval<T &>().initialSigmaThetaDegrees)>> : std::true_type {};
template <class T, class = void>
struct hasWalk : std::false_type {};
template <class T>
struct hasWalk<T, std::void_t<decltype(std::declval<T &>().headingRandomWalk)>> : std::true_type {};
template <class T, class = void>
struct hasWalkDegrees : std::false_type {};
template <class T>
struct hasWalkDegrees<T, std::void_t<decltype(std::declval<T &>().headingRandomWalkDegrees)>> : std::true_type {};
template <class T, class = void>
struct hasIncidence : std::false_type {};
template <class T>
struct hasIncidence<T, std::void_t<decltype(std::declval<T &>().maximumIncidenceAngle)>> : std::true_type {};
template <class T, class = void>
struct hasIncidenceDegrees : std::false_type {};
template <class T>
struct hasIncidenceDegrees<T, std::void_t<decltype(std::declval<T &>().maximumIncidenceAngleDegrees)>> : std::true_type {};
static_assert(!hasInitialSigma<odyssey::ekf::Config>::value &&
                  hasInitialSigmaDegrees<odyssey::ekf::Config>::value,
              "ekf::Config::initialSigmaTheta is initialSigmaThetaDegrees");
static_assert(!hasWalk<odyssey::ekf::Config>::value && hasWalkDegrees<odyssey::ekf::Config>::value,
              "ekf::Config::headingRandomWalk is headingRandomWalkDegrees");
static_assert(!hasIncidence<odyssey::ekf::Config>::value &&
                  hasIncidenceDegrees<odyssey::ekf::Config>::value,
              "ekf::Config::maximumIncidenceAngle is maximumIncidenceAngleDegrees");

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
    sensors[0].yawDegrees = 0;
    sensors[1].offsetX = 6;
    sensors[1].offsetY = -1;
    sensors[1].yawDegrees = 90;
    sensors[2].offsetX = -2;
    sensors[2].offsetY = -6;
    sensors[2].yawDegrees = 180;
    sensors[3].offsetX = -6;
    sensors[3].offsetY = 2;
    sensors[3].yawDegrees = -90;
    return sensors;
}

/** perfect readings of every sensor from a true pose, plus optional noise */
std::vector<Observation> readingsAt(const Pose &truth, const std::vector<SensorModel> &sensors,
                                    std::mt19937 *random = nullptr, float sigma = 0,
                                    const FieldModel &field = kField) {
    std::vector<Observation> readings;
    for (std::size_t i = 0; i < sensors.size(); i++) {
        float range = expectedRange(truth, sensors[i], field);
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
    std::vector<SensorModel> sensors = fourSensors();
    // oblique mounts, so the yaw conversion shows in the theta derivative
    SensorModel frontRight;
    frontRight.offsetX = 3;
    frontRight.offsetY = 4;
    frontRight.yawDegrees = 35;
    sensors.push_back(frontRight);
    SensorModel backLeft;
    backLeft.offsetX = -4;
    backLeft.offsetY = -2;
    backLeft.yawDegrees = -140;
    sensors.push_back(backLeft);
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
    check(compared >= 15, "jacobian compared across enough poses and sensors");

    SensorModel forward;
    const ekf::RangeModel straight = ekf::linearizeRange(Pose(0, 0, 0), forward, kField);
    near(straight.jacobian[0], -1, 1e-6, "moving toward a wall shortens the range 1:1");
    near(straight.jacobian[1], 0, 1e-6, "sliding along a wall leaves the range alone");
    near(straight.cosIncidence, 1, 1e-6, "head-on incidence");
    near(straight.distanceToSegmentEnd, 70.2, 1e-3, "hit at the middle of the wall");
}

void testSensorYawConvention() {
    // an asymmetric box around the origin, so every wall has its own distance
    const FieldModel box = FieldModel::rectangle(-30, 10, -20, 5);
    // facing compass 0 (+y) is math theta pi / 2
    const Pose facingForward(0, 0, kPi / 2);
    SensorModel sensor;
    sensor.yawDegrees = 90;
    const ekf::RangeModel right = ekf::linearizeRange(facingForward, sensor, box);
    near(right.hit.range, 10, 1e-4, "yaw 90 hits the right (+x) wall");
    near(right.jacobian[0], -1, 1e-6, "moving right shortens a right sensor's range");
    sensor.yawDegrees = -90;
    const ekf::RangeModel left = ekf::linearizeRange(facingForward, sensor, box);
    near(left.hit.range, 30, 1e-4, "yaw -90 hits the left (-x) wall");
    near(left.jacobian[0], 1, 1e-6, "moving right lengthens a left sensor's range");
}

void testConfigUnits() {
    // config() hands back the degrees the user passed
    ekf::Config config;
    config.initialSigmaThetaDegrees = 5;
    config.headingRandomWalkDegrees = 6;
    config.maximumIncidenceAngleDegrees = 30;
    config.motionNoise = {0.03f, 0.1f, 0.02f, 3};
    const ekf::Filter filter(config, kField, {});
    check(filter.config().initialSigmaThetaDegrees == 5 && filter.config().headingRandomWalkDegrees == 6 &&
              filter.config().maximumIncidenceAngleDegrees == 30 &&
              filter.config().motionNoise.translationFromRotationDegrees == 0.1f &&
              filter.config().motionNoise.rotationFromTranslationDegrees == 3,
          "config() returns the configured degrees unchanged");
    near(filter.covariance()[2][2], std::pow(5 * kPi / 180, 2), 1e-6,
         "initial heading sigma is in degrees");

    // heading noise per inch translated and per second are degrees
    config.motionNoise = {0, 0, 0, 10};
    config.positionRandomWalk = 0;
    config.initialSigmaThetaDegrees = 0;
    config.headingRandomWalkDegrees = 0;
    ekf::Filter driven(config, kField, {});
    driven.initialize(Pose(0, 0, 0));
    driven.step({5, 0, 0}, {}, 0.05f);
    near(driven.covariance()[2][2], std::pow(50 * kPi / 180, 2), 1e-4,
         "heading noise per inch translated is in degrees");

    config.motionNoise = {0, 0, 0, 0};
    config.headingRandomWalkDegrees = 6;
    ekf::Filter walking(config, kField, {});
    walking.initialize(Pose(0, 0, 0));
    walking.step({}, {}, 4.0f);
    near(walking.covariance()[2][2], std::pow(6 * kPi / 180, 2) * 4, 1e-6,
         "heading random walk is in degrees per sqrt(second)");

    // position noise per degree rotated is inches
    config.headingRandomWalkDegrees = 0;
    config.motionNoise = {0, 0.1f, 0, 0};
    ekf::Filter swung(config, kField, {});
    swung.initialize(Pose(0, 0, 0));
    swung.step({0, 0, kPi / 2}, {}, 0.05f);
    // the initial 1 in sigma plus 9 in (0.1 in/deg * 90 deg) of noise
    near(swung.covariance()[0][0], 1 + 81, 1e-3, "position noise per degree rotated is in inches");
}

void testPrediction() {
    ekf::Config config;
    config.motionNoise = {0, 0, 0, 0};
    config.positionRandomWalk = 0;
    config.headingRandomWalkDegrees = 0;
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
    swing.headingRandomWalkDegrees = 0;
    swing.initialSigmaX = swing.initialSigmaY = 0.1f;
    swing.initialSigmaThetaDegrees = 0.05f * 180 / kPi; // 0.05 rad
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
    angled.yawDegrees = -50; // 50 degrees counterclockwise, into the right wall
    const Pose nearRightWall(50, 0, 0);
    ekf::Filter oblique(ekf::Config{}, kField, {angled});
    oblique.initialize(nearRightWall);
    oblique.step({}, {{0, static_cast<float>(expectedRange(nearRightWall, angled, kField)), 63}},
                 0.05f);
    check(oblique.observationResults()[0].rejection == ObservationRejection::OBLIQUE_INCIDENCE,
          "oblique ray rejected");

    // the incidence limit is in degrees: 35 off the wall's normal fails a 30
    // degree limit and 25 passes it
    ekf::Config strict;
    strict.maximumIncidenceAngleDegrees = 30;
    for (const float incidence : {35.0f, 25.0f}) {
        SensorModel tilted;
        tilted.yawDegrees = -incidence; // counterclockwise toward the right wall
        const Pose aimed(50, 0, 0);
        ekf::Filter tiltedFilter(strict, kField, {tilted});
        tiltedFilter.initialize(aimed);
        tiltedFilter.step({}, {{0, static_cast<float>(expectedRange(aimed, tilted, kField)), 63}},
                          0.05f);
        const ObservationRejection verdict = tiltedFilter.observationResults()[0].rejection;
        check(incidence > 30 ? verdict == ObservationRejection::OBLIQUE_INCIDENCE
                             : verdict == ObservationRejection::NONE,
              "incidence " + std::to_string(incidence) + " against a 30 degree limit");
    }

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
    fixedConfig.initialSigmaThetaDegrees = 0.08f * 180 / kPi; // 0.08 rad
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

/** a filter settled on perfect readings at `start`, with the given sensors */
ekf::Filter settledAt(const ekf::Config &config, const std::vector<SensorModel> &sensors,
                      const Pose &start) {
    ekf::Filter filter(config, kField, sensors);
    filter.initialize(start);
    for (int i = 0; i < 40; i++)
        filter.step({}, readingsAt(start, sensors), 0.05f);
    return filter;
}

/** what a re-acquisition run measured */
struct ShiftRun {
    /** first step (1-based) whose estimate is within 1 in of the truth, 0 if never */
    int stepsToRecover = 0;
    /** worst error after that first step */
    double worstAfter = 0;
    double finalError = 0;
    int reacquisitions = 0;
};

/** settle at `start`, then feed readings from `truth` for `steps` updates */
ShiftRun runShift(const ekf::Config &config, const std::vector<SensorModel> &sensors,
                  const Pose &start, const Pose &truth, int steps) {
    ekf::Filter filter = settledAt(config, sensors, start);
    ShiftRun run;
    for (int i = 1; i <= steps; i++) {
        run.reacquisitions += filter.step({}, readingsAt(truth, sensors), 0.05f).reacquiring;
        const double error = std::hypot(filter.pose().x - truth.x, filter.pose().y - truth.y);
        if (run.stepsToRecover == 0 && error < 1)
            run.stepsToRecover = i;
        else if (run.stepsToRecover != 0)
            run.worstAfter = std::fmax(run.worstAfter, error);
        run.finalError = error;
    }
    return run;
}

void report(const std::string &name, const ShiftRun &run) {
    std::cout << "  " << name << ": recovered after " << run.stepsToRecover << " steps, worst after "
              << run.worstAfter << " in, final error " << run.finalError << " in, "
              << run.reacquisitions << " reacquisitions\n";
}

void testRecoveryBeyondTheGate() {
    // the estimate is more than maximumResidual (12 in) off, so the facing
    // right and left sensors are gated by the fixed limit. Start and end poses
    // straddle the field center so both sensors stay inside their 78 in range
    const std::vector<SensorModel> sensors = fourSensors();
    const ekf::Config config;
    const int limit = static_cast<int>(config.recoverySteps) + 5;
    const ShiftRun shift = runShift(config, sensors, Pose(-7, 0, kPi / 2), Pose(7, 0, kPi / 2), 400);
    report("14 in shift", shift);
    check(shift.stepsToRecover > 0 && shift.stepsToRecover <= limit,
          "a 14 in shift recovers within recoverySteps + 5 steps (took " +
              std::to_string(shift.stepsToRecover) + ")");
    check(shift.worstAfter < 1,
          "the 14 in shift stays recovered (worst " + std::to_string(shift.worstAfter) + " in)");
    check(shift.reacquisitions >= 1, "the 14 in shift reports re-acquisition");

    // both axes at once: x +16 and y -12
    const ShiftRun diagonal =
        runShift(config, sensors, Pose(-8, 6, kPi / 2), Pose(8, -6, kPi / 2), 400);
    report("diagonal shift", diagonal);
    check(diagonal.stepsToRecover > 0 && diagonal.stepsToRecover <= limit,
          "a diagonal shift recovers on both axes (took " +
              std::to_string(diagonal.stepsToRecover) + ")");
    check(diagonal.worstAfter < 1, "the diagonal shift stays recovered (worst " +
                                       std::to_string(diagonal.worstAfter) + " in)");

    // the same 14 in shift with the robot turned 30 degrees: the gradients
    // are no longer axis aligned. Rays meet the walls 30 degrees off
    // perpendicular, so they are longer than the default 78 in sensor range
    std::vector<SensorModel> longSensors = sensors;
    for (SensorModel &sensor : longSensors)
        sensor.maximumRange = 120;
    const float heading = 30 * kPi / 180;
    const Pose before(-7, 0, heading);
    ekf::Filter probe = settledAt(config, longSensors, before);
    check(probe.step({}, readingsAt(before, longSensors), 0.05f).fusedCount == 4,
          "all four rays fuse at 30 degrees");
    const ShiftRun turned = runShift(config, longSensors, before, Pose(7, 0, heading), 400);
    report("14 in shift at 30 degrees", turned);
    check(turned.stepsToRecover > 0 && turned.stepsToRecover <= limit,
          "a 14 in shift recovers at 30 degrees (took " + std::to_string(turned.stepsToRecover) +
              ")");
    check(turned.worstAfter < 1, "the 30 degree shift stays recovered (worst " +
                                     std::to_string(turned.worstAfter) + " in)");
}

void testShiftIsRelativeToTheFusedState() {
    // A reading that fuses later in the step moves the estimate after the
    // facing pair was gated; the jump must be measured from the state it is
    // added to. Sensor 2 faces a diagonal wall (slope 0.4), so a 14 in shift in
    // x changes its range by only 5.6 in: it fuses, and a wide x prior lets it
    // pull x most of the way before the jump. The facing right and left
    // sensors are 14 in off and gated by the fixed limit
    FieldModel field = kField;
    field.segments.push_back({-50, 30, 50, 70});
    std::vector<SensorModel> sensors(3);
    sensors[0].yawDegrees = 90;
    sensors[1].yawDegrees = -90;
    sensors[2].yawDegrees = 0;
    ekf::Config config;
    config.recoverySteps = 1;
    config.initialSigmaX = 5;
    config.initialSigmaY = 0.05f;
    const Pose start(-7, 0, kPi / 2);
    const Pose truth(7, 0, kPi / 2);
    ekf::Filter filter(config, field, sensors);
    filter.initialize(start);
    std::vector<Observation> readings;
    for (std::size_t i = 0; i < sensors.size(); i++)
        readings.push_back({i, static_cast<float>(expectedRange(truth, sensors[i], field)), 63});
    const ekf::StepStatus status = filter.step({}, readings, 0.05f);
    const double error = std::hypot(filter.pose().x - truth.x, filter.pose().y - truth.y);
    std::cout << "  fused after the gated pair, then jumped: fused " << status.fusedCount
              << ", final error " << error << " in\n";
    check(filter.observationResults()[2].rejection == ObservationRejection::NONE,
          "the diagonal wall reading fuses");
    check(status.reacquiring, "the gated facing pair re-acquires");
    check(error < 0.5, "the jump lands on the truth after a later fusion (error " +
                           std::to_string(error) + " in)");

    // the same over a whole window: a shallower diagonal wall fuses on every
    // update and pulls x 1 to 2 in closer each time while the facing pair
    // stays 15 to 20 in off, past the gate. The jump must cover only what is
    // left, not the window's average distance again
    FieldModel box = FieldModel::rectangle(-50, 50, -50, 50);
    box.segments.push_back({-50, 22.5f, 50, 37.5f});
    ekf::Config windowConfig;
    windowConfig.initialSigmaX = 3;
    windowConfig.initialSigmaY = 0.05f;
    const Pose windowTruth(13, 0, kPi / 2);
    ekf::Filter windowed(windowConfig, box, sensors);
    windowed.initialize(start);
    std::vector<Observation> windowReadings;
    for (std::size_t i = 0; i < sensors.size(); i++)
        windowReadings.push_back({i, static_cast<float>(expectedRange(windowTruth, sensors[i], box)), 63});
    double pulled = 0;
    double landed = -1;
    for (int i = 0; i < 10 && landed < 0; i++) {
        const float before = windowed.pose().x;
        const ekf::StepStatus step = windowed.step({}, windowReadings, 0.05f);
        if (step.reacquiring)
            landed = std::fabs(windowed.pose().x - windowTruth.x);
        else
            pulled += windowed.pose().x - before;
    }
    check(pulled > 3, "the diagonal wall pulls x during the window (" + std::to_string(pulled) +
                          " in)");
    check(landed >= 0 && landed < 0.5,
          "a jump after fusions moved the estimate lands on the truth (error " +
              std::to_string(landed) + " in)");

    // driving along the shift moves the robot and the estimate alike: the
    // shift stays 14 in, and the jump must be the whole of it
    const std::vector<SensorModel> four = fourSensors();
    const Pose driveStart(-7, 0, kPi / 2);
    ekf::Filter driving = settledAt(ekf::Config{}, four, driveStart);
    Pose driveTruth(driveStart.x + 14, driveStart.y, driveStart.theta);
    OdometryDelta rightward;
    rightward.rightward = 0.75f; // 15 in/s toward +x
    double drivingError = -1;
    for (int i = 0; i < 10 && drivingError < 0; i++) {
        driveTruth = compose(driveTruth, rightward);
        if (driving.step(rightward, readingsAt(driveTruth, four), 0.05f).reacquiring)
            drivingError = std::fabs(driving.pose().x - driveTruth.x);
    }
    check(drivingError >= 0 && drivingError < 0.5,
          "a jump while driving along the shift lands on the truth (error " +
              std::to_string(drivingError) + " in)");
}

void testRecoveryIgnoresUnrelatedReadings() {
    const std::vector<SensorModel> sensors = fourSensors();
    const Pose start(0, 0, kPi / 2);
    const ekf::Config config;

    // what sigmaX settles at with perfect readings
    ekf::Filter clean = settledAt(config, sensors, start);
    for (int i = 0; i < 400; i++)
        clean.step({}, readingsAt(start, sensors), 0.05f);
    const double baselineSigma = std::sqrt(clean.covariance()[0][0]);

    // a robot beside the right sensor (short) and a gap in front of the front
    // sensor (long) are on different axes: not a pose shift
    ekf::Filter filter = settledAt(config, sensors, start);
    int reacquisitions = 0;
    double worstMove = 0;
    for (int i = 0; i < 400; i++) {
        std::vector<Observation> readings = readingsAt(start, sensors);
        readings[1].range -= 10;
        readings[0].range += 10;
        reacquisitions += filter.step({}, readings, 0.05f).reacquiring;
        worstMove =
            std::fmax(worstMove, std::hypot(filter.pose().x - start.x, filter.pose().y - start.y));
    }
    const double sigma = std::sqrt(filter.covariance()[0][0]);
    std::cout << "  short right + long front: " << reacquisitions << " reacquisitions, worst move "
              << worstMove << " in, sigmaX " << sigma << " (baseline " << baselineSigma << ")\n";
    check(reacquisitions == 0, "short and long readings on different axes do not re-acquire");
    check(worstMove < 0.5,
          "unrelated readings do not move the estimate (worst " + std::to_string(worstMove) + " in)");
    check(sigma < baselineSigma + 0.1,
          "unrelated readings do not inflate the uncertainty (sigmaX " + std::to_string(sigma) + ")");

    // facing sensors that disagree about the shift: an obstacle shortens the
    // right reading by 10 in while the left reads 3 in long. A real shift
    // would change both by the same amount. A precise sensor model makes 3 in
    // an outlier on its own
    ekf::Config precise;
    precise.rangeSigmaFraction = 0.005f;
    precise.rangeSigmaMinimum = 0.3f;
    ekf::Filter mismatched = settledAt(precise, sensors, start);
    reacquisitions = 0;
    worstMove = 0;
    for (int i = 0; i < 200; i++) {
        std::vector<Observation> readings = readingsAt(start, sensors);
        readings[1].range -= 10;
        readings[3].range += 3;
        reacquisitions += mismatched.step({}, readings, 0.05f).reacquiring;
        worstMove = std::fmax(
            worstMove, std::hypot(mismatched.pose().x - start.x, mismatched.pose().y - start.y));
        if (i == 0)
            check(mismatched.observationResults()[3].rejection == ObservationRejection::RESIDUAL_GATE,
                  "the 3 in long reading is gated");
    }
    check(reacquisitions == 0, "facing readings with mismatched shifts do not re-acquire");
    check(worstMove < 0.5, "mismatched facing readings do not move the estimate (worst " +
                               std::to_string(worstMove) + " in)");

    // facing sensors that are both long, or both short, are not a shift
    for (const float change : {10.0f, -10.0f}) {
        ekf::Filter both = settledAt(config, sensors, start);
        reacquisitions = 0;
        worstMove = 0;
        for (int i = 0; i < 200; i++) {
            std::vector<Observation> readings = readingsAt(start, sensors);
            readings[1].range += change;
            readings[3].range += change;
            reacquisitions += both.step({}, readings, 0.05f).reacquiring;
            worstMove =
                std::fmax(worstMove, std::hypot(both.pose().x - start.x, both.pose().y - start.y));
        }
        const std::string which = change > 0 ? "both long" : "both short";
        check(reacquisitions == 0, "facing sensors reading " + which + " do not re-acquire");
        check(worstMove < 0.5, "facing sensors reading " + which + " do not move the estimate");
    }
}

void testSteadyShiftWindow() {
    const std::vector<SensorModel> sensors = fourSensors();
    const Pose start(-7, 0, kPi / 2);
    const Pose truth(7, 0, kPi / 2);

    // the sensors' real noise (5% of range) must not restart the window
    // every step: a 14 in shift still recovers
    std::mt19937 random(7);
    int recovered = 0;
    int reacquisitions = 0;
    ekf::Filter noisy = settledAt(ekf::Config{}, sensors, start);
    for (int i = 1; i <= 200; i++) {
        std::vector<Observation> readings = readingsAt(truth, sensors);
        for (Observation &reading : readings) {
            std::normal_distribution<float> noise(0, 0.05f * reading.range);
            reading.range += noise(random);
        }
        reacquisitions += noisy.step({}, readings, 0.05f).reacquiring;
        if (recovered == 0 && std::hypot(noisy.pose().x - truth.x, noisy.pose().y - truth.y) < 1.5)
            recovered = i;
    }
    std::cout << "  noisy 14 in shift: recovered after " << recovered << " steps, " << reacquisitions
              << " reacquisitions\n";
    check(recovered > 0 && recovered <= 60, "a 14 in shift recovers through range noise");

    // a second collision right after the first: the window must start clean
    ekf::Filter twice = settledAt(ekf::Config{}, sensors, start);
    for (int i = 0; i < 40; i++)
        twice.step({}, readingsAt(truth, sensors), 0.05f);
    near(twice.pose().x, truth.x, 1.0, "first of two shifts recovers");
    const Pose second(-3, 0, kPi / 2);
    for (int i = 0; i < 60; i++)
        twice.step({}, readingsAt(second, sensors), 0.05f);
    near(twice.pose().x, second.x, 1.0, "second shift recovers from a clean window");

    // x is 14 in off with both x readings gated every step; y is 10 in off and
    // the front reading sits near its gate, gated one step and fused the next.
    // The y pair coming and going must not restart the window on x
    const Pose offset(-7, -5, kPi / 2);
    ekf::Filter flapping = settledAt(ekf::Config{}, sensors, offset);
    const Pose shifted(offset.x + 14, offset.y + 10, kPi / 2);
    int xRecovered = 0;
    for (int i = 1; i <= 60 && xRecovered == 0; i++) {
        std::vector<Observation> readings = readingsAt(shifted, sensors);
        if (i % 2 == 1)
            readings[0].range += 2.5f;
        flapping.step({}, readings, 0.05f);
        if (std::fabs(flapping.pose().x - shifted.x) < 1)
            xRecovered = i;
    }
    std::cout << "  x shift with a flapping y pair: recovered after " << xRecovered << " steps\n";
    check(xRecovered > 0 && xRecovered <= static_cast<int>(ekf::Config{}.recoverySteps),
          "a pair coming and going on one axis doesn't restart the window on the other (took " +
              std::to_string(xRecovered) + ")");

    // the same shove with the front sensor out of range, so y has only a long
    // reading, and the x pair blocked further on every other update: nothing
    // fuses, and the updates without a pair must not stop x recovering
    ekf::Filter gaps = settledAt(ekf::Config{}, sensors, offset);
    int gapRecovered = 0;
    for (int i = 1; i <= 60 && gapRecovered == 0; i++) {
        std::vector<Observation> readings = readingsAt(shifted, sensors);
        readings[0].range = 0;
        if (i % 2 == 0)
            readings[1].range -= 12;
        gaps.step({}, readings, 0.05f);
        if (std::fabs(gaps.pose().x - shifted.x) < 1)
            gapRecovered = i;
    }
    check(gapRecovered > 0 && gapRecovered <= static_cast<int>(ekf::Config{}.recoverySteps),
          "an x pair seen on every other update, with nothing fused between, recovers (took " +
              std::to_string(gapRecovered) + ")");

    // the same, but with no long reading inside maximumResidual: the back
    // sensor is blocked short instead and the x readings are 14 in off, past
    // the 12 in limit. An update with nothing fused still says nothing
    // against the x track
    ekf::Filter farGaps = settledAt(ekf::Config{}, sensors, offset);
    int farRecovered = 0;
    for (int i = 1; i <= 60 && farRecovered == 0; i++) {
        std::vector<Observation> readings = readingsAt(shifted, sensors);
        readings[0].range = 0;
        readings[2].range -= 20;
        if (i % 2 == 0)
            readings[1].range -= 12;
        farGaps.step({}, readings, 0.05f);
        if (std::fabs(farGaps.pose().x - shifted.x) < 1)
            farRecovered = i;
    }
    check(farRecovered > 0 && farRecovered <= static_cast<int>(ekf::Config{}.recoverySteps),
          "an x pair beyond maximumResidual seen on every other update, with nothing fused "
          "between, recovers (took " +
              std::to_string(farRecovered) + ")");

    // only the side sensors, nothing fusing, a long reading inside the limit
    // every update, and a partner robot that makes the pairs disagree on
    // alternate updates (5 in, then 12.5 in): no direction ever makes the
    // count, but the window still widens instead of staying tight for good
    const std::vector<SensorModel> sides = {sensors[1], sensors[3]};
    const Pose sideStart(-7, 0, kPi / 2);
    ekf::Filter contradicted(ekf::Config{}, kField, sides);
    contradicted.initialize(sideStart);
    for (int i = 0; i < 60; i++)
        contradicted.step({}, readingsAt(sideStart, sides), 0.05f);
    const double tightSigma = std::sqrt(contradicted.covariance()[0][0]);
    int contradictionWidened = 0;
    for (int i = 1; i <= 20 && contradictionWidened == 0; i++) {
        std::vector<Observation> readings = readingsAt(sideStart, sides);
        readings[1].range += i % 2 ? 8.0f : 12.0f;  // left long
        readings[0].range -= i % 2 ? 9.5f : 21.0f; // right short, by a partner robot
        if (contradicted.step({}, readings, 0.05f).reacquiring)
            contradictionWidened = i;
    }
    check(contradictionWidened > 0 && contradictionWidened <= static_cast<int>(ekf::Config{}.recoverySteps),
          "a window of pairs that keep contradicting each other still widens (at update " +
              std::to_string(contradictionWidened) + ")");
    check(std::sqrt(contradicted.covariance()[0][0]) > 2 * tightSigma,
          "and the uncertainty grows (sigmaX " +
              std::to_string(std::sqrt(contradicted.covariance()[0][0])) + ")");

    // a window of steady pairs broken by an update with no agreeing pair (both
    // short readings 7 in further off): the pairs before it don't move the
    // estimate on their own, and the next unbroken window recovers
    const FieldModel box = FieldModel::rectangle(-40, 40, -40, 40);
    const Pose origin(0, 0, kPi / 2);
    const Pose collided(8, 8, kPi / 2);
    ekf::Filter broken(ekf::Config{}, box, sensors);
    broken.initialize(origin);
    for (int i = 0; i < 40; i++)
        broken.step({}, readingsAt(origin, sensors, nullptr, 0, box), 0.05f);
    const int window = static_cast<int>(ekf::Config{}.recoverySteps);
    for (int i = 1; i <= window; i++) {
        std::vector<Observation> readings = readingsAt(collided, sensors, nullptr, 0, box);
        if (i == window) {
            readings[0].range -= 7;
            readings[1].range -= 7;
        }
        broken.step({}, readings, 0.05f);
    }
    near(std::hypot(broken.pose().x - origin.x, broken.pose().y - origin.y), 0, 0.5,
         "a broken window doesn't jump on the pairs before the break");
    for (int i = 1; i <= window; i++)
        broken.step({}, readingsAt(collided, sensors, nullptr, 0, box), 0.05f);
    near(std::hypot(broken.pose().x - collided.x, broken.pose().y - collided.y), 0, 0.5,
         "the next unbroken window recovers");

    // the back sensor reads 11 in long throughout (it sees over a low
    // element) while the robot recovers from a 14 in shove along x. For a
    // few updates a robot crossing the front beam makes that reading 11 in
    // short: a y pair seen on fewer than recoverySteps updates must not get
    // into the jump
    const auto crossingRuns = {std::make_pair(1, 1), std::make_pair(3, 1), std::make_pair(1, 2),
                               std::make_pair(3, 2), std::make_pair(1, 4), std::make_pair(2, 3)};
    for (const auto &[crossing, length] : crossingRuns) {
        const std::string name = std::to_string(length) + "-update crossing from update " +
                                 std::to_string(crossing);
        const auto withLowElement = [&](const Pose &pose) {
            std::vector<Observation> readings = readingsAt(pose, sensors);
            readings[2].range += 11;
            return readings;
        };
        ekf::Filter crossed(ekf::Config{}, kField, sensors);
        crossed.initialize(start);
        for (int i = 0; i < 40; i++)
            crossed.step({}, withLowElement(start), 0.05f);
        const Pose shoved(crossed.pose().x + 14, crossed.pose().y, kPi / 2);
        for (int i = 1; i <= 60; i++) {
            std::vector<Observation> readings = withLowElement(shoved);
            if (i >= crossing && i < crossing + length)
                readings[0].range -= 11;
            crossed.step({}, readings, 0.05f);
        }
        near(crossed.pose().x, shoved.x, 1.0, "the x shift recovers past a " + name);
        near(crossed.pose().y, shoved.y, 1.0, "a " + name + " doesn't move y");
    }

    // no collision: the side sensors drop out, the back reads 11 in long over
    // a low element, and a robot approaching the front matches it for one
    // update before stopping 30 in short. The updates after count only as
    // long readings with nothing fused, so the window ends on them, and one
    // update's pair must not move the estimate
    const auto approaching = [&](float frontShort) {
        std::vector<Observation> readings = readingsAt(start, sensors);
        readings[2].range += 11;
        readings[0].range -= frontShort;
        readings[1].range = 0;
        readings[3].range = 0;
        return readings;
    };
    ekf::Filter alone = settledAt(ekf::Config{}, sensors, start);
    bool widened = false;
    for (int i = 1; i <= static_cast<int>(ekf::Config{}.recoverySteps); i++)
        widened = alone.step({}, approaching(i == 1 ? 11 : 30), 0.05f).reacquiring || widened;
    check(widened, "long readings with nothing fused still widen the uncertainty");
    near(std::hypot(alone.pose().x - start.x, alone.pose().y - start.y), 0, 0.5,
         "a pair seen on one update doesn't move the estimate at the end of the window");

    // steps with gated readings and facing pairs reuse the filter's storage:
    // nothing is allocated on the brain's heap every update
    ekf::Filter steady = settledAt(ekf::Config{}, sensors, start);
    const std::vector<Observation> gatedReadings = readingsAt(truth, sensors);
    steady.step({}, gatedReadings, 0.05f);
    allocationCount = 0;
    countAllocations = true;
    for (int i = 0; i < 3; i++)
        steady.step({}, gatedReadings, 0.05f);
    countAllocations = false;
    check(allocationCount == 0, "a step with gated readings allocates nothing (" +
                                    std::to_string(allocationCount) + " allocations)");

    // a copy of a filter re-acquires like the original
    const ekf::Filter original = settledAt(ekf::Config{}, sensors, start);
    ekf::Filter copy(original);
    for (int i = 0; i < 40; i++)
        copy.step({}, readingsAt(truth, sensors), 0.05f);
    near(copy.pose().x, truth.x, 1.0, "a copied filter re-acquires");
}

void testKnownAnomalies() {
    // sensors: 0 front (+y), 1 right (+x), 2 back (-y), 3 left (-x); the
    // robot faces +y, so the front and back sensors measure y
    const std::vector<SensorModel> sensors = fourSensors();
    const Pose start(-7, 0, kPi / 2);

    // the back sensor sees 11 in past the wall it should meet (over a low
    // element) while the front sensor confirms the estimate; then a partner
    // robot parks 11 in in front of the front sensor, standing or creeping
    // closer. Together they look like an 11 in shift along y, but the long
    // reading was already known to be off the map
    for (const float creep : {0.0f, 0.5f, 1.0f}) {
        ekf::Filter filter(ekf::Config{}, kField, sensors);
        filter.initialize(start);
        for (int i = 0; i < 40; i++) {
            std::vector<Observation> readings = readingsAt(start, sensors);
            readings[2].range += 11;
            filter.step({}, readings, 0.05f);
        }
        int reacquisitions = 0;
        double worstMove = 0;
        float gap = 11;
        for (int i = 0; i < 200; i++) {
            std::vector<Observation> readings = readingsAt(start, sensors);
            readings[2].range += 11;
            readings[0].range -= gap;
            gap = std::fmin(gap + creep, 40.0f);
            reacquisitions += filter.step({}, readings, 0.05f).reacquiring;
            worstMove = std::fmax(worstMove, std::fabs(filter.pose().y - start.y));
        }
        const std::string speed = std::to_string(static_cast<int>(creep * 20)) + " in/s";
        check(reacquisitions == 0,
              "a partner robot at " + speed + " beside a known long reading doesn't re-acquire");
        check(worstMove < 0.5, "a partner robot at " + speed +
                                   " beside a known long reading doesn't move y (worst " +
                                   std::to_string(worstMove) + " in)");
    }

    // the same during a genuine 14 in collision along x: x still recovers,
    // and y stays put however long the partner robot stays
    {
        ekf::Filter filter(ekf::Config{}, kField, sensors);
        filter.initialize(start);
        for (int i = 0; i < 40; i++) {
            std::vector<Observation> readings = readingsAt(start, sensors);
            readings[2].range += 11;
            filter.step({}, readings, 0.05f);
        }
        const Pose truth(start.x + 14, start.y, start.theta);
        for (int i = 0; i < 100; i++) {
            std::vector<Observation> readings = readingsAt(truth, sensors);
            readings[2].range += 11;
            readings[0].range -= 11;
            filter.step({}, readings, 0.05f);
        }
        near(filter.pose().x, truth.x, 0.5, "x recovers beside a known long reading");
        near(filter.pose().y, truth.y, 0.5, "y stays put beside a known long reading");
    }

    // the other way round: a partner robot 20 in in front of the front sensor
    // while the back one confirms the estimate, then it shoves the robot 14 in
    // toward the front wall and leaves. The front reading (14 in short) is
    // within noise of the obstacle it knew, but the back reading is long and
    // nothing explains that: y still recovers. Further back, so both stay in
    // range after the shove
    {
        const Pose back(start.x, start.y - 10, start.theta);
        ekf::Filter filter = settledAt(ekf::Config{}, sensors, back);
        for (int i = 0; i < 40; i++) {
            std::vector<Observation> readings = readingsAt(back, sensors);
            readings[0].range -= 20;
            filter.step({}, readings, 0.05f);
        }
        const Pose truth(back.x, back.y + 14, back.theta);
        int recovered = 0;
        for (int i = 1; i <= 60 && recovered == 0; i++) {
            filter.step({}, readingsAt(truth, sensors), 0.05f);
            if (std::fabs(filter.pose().y - truth.y) < 1)
                recovered = i;
        }
        check(recovered > 0 && recovered <= static_cast<int>(ekf::Config{}.recoverySteps),
              "a shove by a partner robot the front sensor knew still recovers (took " +
                  std::to_string(recovered) + ")");
    }

    // a partner robot 10 in in front of the front sensor, then gone: the
    // reading is within noise of the obstacle, nearer the map, and the sensor
    // fuses again within recoverySteps updates
    {
        ekf::Filter filter = settledAt(ekf::Config{}, sensors, start);
        for (int i = 0; i < 40; i++) {
            std::vector<Observation> readings = readingsAt(start, sensors);
            readings[0].range -= 10;
            filter.step({}, readings, 0.05f);
        }
        int fusedAgain = 0;
        for (int i = 1; i <= 20 && fusedAgain == 0; i++) {
            filter.step({}, readingsAt(start, sensors), 0.05f);
            if (filter.observationResults()[0].rejection == ObservationRejection::NONE)
                fusedAgain = i;
        }
        check(fusedAgain > 0 && fusedAgain <= static_cast<int>(ekf::Config{}.recoverySteps) + 1,
              "a sensor fuses again once its obstacle leaves (after " +
                  std::to_string(fusedAgain) + " updates)");
    }

    // a sensor that only reads a little long (mounting off by 3 in) is biased,
    // not blocked: it keeps being fused
    {
        ekf::Filter filter = settledAt(ekf::Config{}, sensors, start);
        int backFused = 0;
        for (int i = 0; i < 100; i++) {
            std::vector<Observation> readings = readingsAt(start, sensors);
            readings[2].range += 3;
            filter.step({}, readings, 0.05f);
            backFused += filter.observationResults()[2].rejection == ObservationRejection::NONE;
        }
        check(backFused == 100,
              "a slightly biased sensor keeps fusing (" + std::to_string(backFused) + "/100)");
    }
}

void testFacingPairMustBeConsistent() {
    // The reviewer's scenario: walls ~40 in away, one sensor reads 20 in long
    // (it sees over a low element that is in the map) and the facing sensor
    // reads 13 in short (a partner robot). 7 in apart is inside the 8.5 in
    // that 3 sigma allowed at this range, but not the 5 in that 2 sigma does
    const FieldModel box = FieldModel::rectangle(-40, 40, -40, 40);
    const std::vector<SensorModel> sensors = fourSensors();
    const Pose start(0, 0, kPi / 2);
    ekf::Filter filter(ekf::Config{}, box, sensors);
    filter.initialize(start);
    int reacquisitions = 0;
    double worstMove = 0;
    for (int i = 0; i < 400; i++) {
        std::vector<Observation> readings = readingsAt(start, sensors, nullptr, 0, box);
        readings[3].range += 20;
        readings[1].range -= 13;
        reacquisitions += filter.step({}, readings, 0.05f).reacquiring;
        worstMove = std::fmax(worstMove, std::hypot(filter.pose().x, filter.pose().y));
        if (i == 0)
            check(filter.observationResults()[1].rejection == ObservationRejection::RESIDUAL_GATE &&
                      filter.observationResults()[3].rejection == ObservationRejection::RESIDUAL_GATE,
                  "both facing readings are gated");
    }
    std::cout << "  +20 long, -13 short at 40 in: " << reacquisitions << " reacquisitions, worst move "
              << worstMove << " in\n";
    check(reacquisitions == 0, "unrelated long and short readings 40 in out do not re-acquire");
    check(worstMove < 0.5, "unrelated long and short readings do not move the estimate (worst " +
                               std::to_string(worstMove) + " in)");

    // a partner robot that swings in and out of the right beam while the left
    // reads long: each step has a pair the sensors' noise allows, but the shift
    // they imply keeps changing, so it is not one steady error
    std::vector<SensorModel> longSensors = sensors;
    for (SensorModel &sensor : longSensors)
        sensor.maximumRange = 120;
    ekf::Filter swinging = settledAt(ekf::Config{}, longSensors, start);
    reacquisitions = 0;
    worstMove = 0;
    for (int i = 0; i < 400; i++) {
        std::vector<Observation> readings = readingsAt(start, longSensors);
        readings[3].range += 22;
        readings[1].range -= i % 2 == 0 ? 12.5f : 31.0f;
        reacquisitions += swinging.step({}, readings, 0.05f).reacquiring;
        worstMove = std::fmax(worstMove, std::hypot(swinging.pose().x - start.x,
                                                    swinging.pose().y - start.y));
    }
    std::cout << "  swinging short reading: " << reacquisitions << " reacquisitions, worst move "
              << worstMove << " in\n";
    check(reacquisitions == 0, "a pair whose shift keeps changing does not re-acquire");
    check(worstMove < 0.5, "a pair whose shift keeps changing does not move the estimate (worst " +
                               std::to_string(worstMove) + " in)");
}

/** the rectangle with its bottom wall replaced by `pieces` */
FieldModel withBottomWall(const std::vector<Segment> &pieces) {
    FieldModel field;
    for (const Segment &segment : kField.segments)
        if (!(segment.y1 == segment.y2 && segment.y1 < 0))
            field.segments.push_back(segment);
    field.segments.insert(field.segments.end(), pieces.begin(), pieces.end());
    return field;
}

/** why a sensor aimed down at the bottom wall from (x, 0) is or is not fused */
ObservationRejection downwardRejection(const FieldModel &field, float x, float *distance) {
    SensorModel down;
    down.yawDegrees = 90;
    const Pose pose(x, 0, 0);
    if (distance != nullptr)
        *distance = ekf::linearizeRange(pose, down, field).distanceToSegmentEnd;
    ekf::Filter filter(ekf::Config{}, field, {down});
    filter.initialize(pose);
    filter.step({}, {{0, static_cast<float>(expectedRange(pose, down, field)), 63}}, 0.05f);
    return filter.observationResults()[0].rejection;
}

void testFilterMatchesLinearizeRange() {
    // The filter looks each wall's extent and junctions up in a table built
    // once; linearizeRange works them out per call. Both must give the same
    // verdict on every ray. The map has a split wall, a T junction on the
    // bottom wall, a T junction on the right wall, a free-standing ledge and a
    // corner of two segments that meet at an angle
    const float edge = -70.2f;
    FieldModel field = withBottomWall({{-70.2f, edge, -20, edge}, {-20, edge, 15, edge}, {15, edge, 70.2f, edge}});
    field.segments.push_back({0, edge, 0, -40});
    field.segments.push_back({40, 10, 70.2f, 10});
    field.segments.push_back({-30, 20, -30, 45});
    field.segments.push_back({-50, 30, -35, 50});
    field.segments.push_back({-35, 50, -10, 50});

    const ekf::Config config;
    std::mt19937 random(11);
    std::uniform_real_distribution<float> position(-68, 68);
    std::uniform_real_distribution<float> heading(-kPi, kPi);
    std::uniform_real_distribution<float> yaw(-180, 180);
    std::size_t checked = 0;
    std::size_t nearCorner = 0;
    std::size_t mismatches = 0;
    for (int trial = 0; trial < 3000; trial++) {
        SensorModel sensor;
        sensor.offsetX = 2;
        sensor.offsetY = -1;
        sensor.yawDegrees = yaw(random);
        sensor.maximumRange = 100;
        const Pose pose(position(random), position(random), heading(random));
        ekf::Filter filter(config, field, {sensor});
        filter.initialize(pose);
        const ekf::RangeModel model = ekf::linearizeRange(pose, sensor, field);
        // a reading outside the sensor's own range never reaches the filter's gates
        const bool usable = model.hit.range >= 2 && model.hit.range <= sensor.maximumRange;
        const float range = usable ? model.hit.range : 10.0f;
        filter.step({}, {{0, range, 63}}, 0);

        ObservationRejection expected = ObservationRejection::NONE;
        if (!std::isfinite(model.hit.range))
            expected = ObservationRejection::NO_MAP_INTERSECTION;
        else if (model.hit.range > sensor.maximumRange)
            expected = ObservationRejection::EXPECTED_OUT_OF_RANGE;
        else if (model.cosIncidence < std::cos(config.maximumIncidenceAngleDegrees * kPi / 180))
            expected = ObservationRejection::OBLIQUE_INCIDENCE;
        else if (model.distanceToSegmentEnd < config.cornerMargin)
            expected = ObservationRejection::NEAR_CORNER;
        const ObservationRejection actual = filter.observationResults()[0].rejection;
        // a reading that passes every geometric gate is fused or gated by
        // its residual; the free function has no opinion on that
        const bool agree = expected == ObservationRejection::NONE
                               ? (actual == ObservationRejection::NONE ||
                                  actual == ObservationRejection::RESIDUAL_GATE)
                               : actual == expected;
        mismatches += agree ? 0 : 1;
        nearCorner += expected == ObservationRejection::NEAR_CORNER;
        checked++;
    }
    std::cout << "  filter vs linearizeRange: " << checked << " rays, " << nearCorner
              << " near a corner, " << mismatches << " mismatches\n";
    check(mismatches == 0, "the filter's table agrees with linearizeRange on every ray");
    check(nearCorner > 100, "the map exercises corners and junctions");
}

void testCornerMargin() {
    // the bottom wall as six 23.4 in pieces, shuffled, some listed backwards
    const float edge = -70.2f;
    std::vector<Segment> pieces;
    for (int i = 0; i < 6; i++)
        pieces.push_back({edge + 23.4f * i, edge, edge + 23.4f * (i + 1), edge});
    for (const int reversed : {0, 3, 4})
        pieces[reversed] = {pieces[reversed].x2, edge, pieces[reversed].x1, edge};
    const std::size_t order[6] = {3, 0, 5, 1, 4, 2};
    std::vector<Segment> shuffled;
    for (const std::size_t index : order)
        shuffled.push_back(pieces[index]);
    // the junction between pieces 2 and 3 is at x = 0
    const FieldModel split = withBottomWall(shuffled);

    float distance = 0;
    check(downwardRejection(split, 1.0f, &distance) == ObservationRejection::NONE,
          "a ray 1 in past a junction between collinear pieces fuses");
    near(distance, 69.2, 0.05, "distance is measured to the end of the whole wall");
    check(downwardRejection(split, -1.0f, nullptr) == ObservationRejection::NONE,
          "a ray 1 in before a junction fuses");
    check(downwardRejection(split, -69.2f, &distance) == ObservationRejection::NEAR_CORNER,
          "a ray 1 in from the true field corner is still near a corner");
    near(distance, 1, 0.05, "distance to the true corner");
    check(downwardRejection(split, 69.2f, nullptr) == ObservationRejection::NEAR_CORNER,
          "the far end of the split wall is a corner too");

    // a gap between pieces is a break in the wall, so it is an end
    const FieldModel gapped = withBottomWall({{edge, edge, -1, edge}, {1, edge, 70.2f, edge}});
    check(downwardRejection(gapped, 2.0f, nullptr) == ObservationRejection::NEAR_CORNER,
          "a ray 1 in from the end of a piece with a gap beyond it is near a corner");

    // a perpendicular segment that meets the wall mid-span is a corner for
    // the wall it touches, whether or not the wall is split there
    const Segment spur = {0, edge, 0, -50};
    FieldModel tee = withBottomWall({{edge, edge, 70.2f, edge}});
    tee.segments.push_back(spur);
    check(downwardRejection(tee, 1.0f, &distance) == ObservationRejection::NEAR_CORNER,
          "a ray 1 in from a T junction on a single wall is near a corner");
    near(distance, 1, 0.05, "distance to the T junction");
    check(downwardRejection(tee, 10.0f, nullptr) == ObservationRejection::NONE,
          "a ray 10 in from the T junction fuses");
    FieldModel splitTee = withBottomWall({{edge, edge, 0, edge}, {70.2f, edge, 0, edge}});
    splitTee.segments.push_back(spur);
    check(downwardRejection(splitTee, 1.0f, nullptr) == ObservationRejection::NEAR_CORNER,
          "a T junction at a split in the wall is a corner");

    // identical, reversed, and overlapping segments must not loop forever
    const FieldModel duplicated = withBottomWall({{edge, edge, 70.2f, edge},
                                                  {edge, edge, 70.2f, edge},
                                                  {70.2f, edge, edge, edge},
                                                  {-30, edge, 30, edge}});
    check(downwardRejection(duplicated, 2.8f, nullptr) == ObservationRejection::NONE,
          "duplicate segments terminate and still fuse mid-wall");
    check(downwardRejection(duplicated, -69.2f, nullptr) == ObservationRejection::NEAR_CORNER,
          "duplicate segments still leave the corner");

    // a feature narrower than 2 * cornerMargin is never fusable
    FieldModel post = kField;
    post.segments.push_back({-2, -30, 2, -30});
    check(downwardRejection(post, 0.0f, &distance) == ObservationRejection::NEAR_CORNER,
          "a feature narrower than 2 * cornerMargin is rejected");
    near(distance, 2, 0.05, "a 4 in feature has at most 2 in to its end");
}

} // namespace

int main() {
    testJacobian();
    testSensorYawConvention();
    testConfigUnits();
    testPrediction();
    testConvergence();
    testTracksThroughOdometryDrift();
    testGates();
    testHeading();
    testLatencyNoise();
    testRecovery();
    testRecoveryBeyondTheGate();
    testShiftIsRelativeToTheFusedState();
    testRecoveryIgnoresUnrelatedReadings();
    testSteadyShiftWindow();
    testFacingPairMustBeConsistent();
    testKnownAnomalies();
    testCornerMargin();
    testFilterMatchesLinearizeRange();
    testCovarianceHealth();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All EKF tests passed\n";
    return EXIT_SUCCESS;
}

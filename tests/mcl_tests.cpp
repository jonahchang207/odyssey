#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "odyssey/mcl.hpp"

namespace {

// Compile-time guard: every degree-valued field carries a Degrees suffix, so code
// written for the old radian units fails to compile instead of misbehaving.
template <class T, class = void>
struct hasYaw : std::false_type {};
template <class T>
struct hasYaw<T, std::void_t<decltype(std::declval<T &>().yaw)>> : std::true_type {};
template <class T, class = void>
struct hasYawDegrees : std::false_type {};
template <class T>
struct hasYawDegrees<T, std::void_t<decltype(std::declval<T &>().yawDegrees)>> : std::true_type {};
template <class T, class = void>
struct hasInitialSigma : std::false_type {};
template <class T>
struct hasInitialSigma<T, std::void_t<decltype(std::declval<T &>().initialSigmaTheta)>> : std::true_type {};
template <class T, class = void>
struct hasInitialSigmaDegrees : std::false_type {};
template <class T>
struct hasInitialSigmaDegrees<T, std::void_t<decltype(std::declval<T &>().initialSigmaThetaDegrees)>> : std::true_type {};
template <class T, class = void>
struct hasRoughening : std::false_type {};
template <class T>
struct hasRoughening<T, std::void_t<decltype(std::declval<T &>().rougheningSigmaTheta)>> : std::true_type {};
template <class T, class = void>
struct hasRougheningDegrees : std::false_type {};
template <class T>
struct hasRougheningDegrees<T, std::void_t<decltype(std::declval<T &>().rougheningSigmaThetaDegrees)>> : std::true_type {};
template <class T, class = void>
struct hasTranslationFromRotation : std::false_type {};
template <class T>
struct hasTranslationFromRotation<T, std::void_t<decltype(std::declval<T &>().translationFromRotation)>> : std::true_type {};
template <class T, class = void>
struct hasTranslationFromRotationDegrees : std::false_type {};
template <class T>
struct hasTranslationFromRotationDegrees<T, std::void_t<decltype(std::declval<T &>().translationFromRotationDegrees)>> : std::true_type {};
template <class T, class = void>
struct hasRotationFromTranslation : std::false_type {};
template <class T>
struct hasRotationFromTranslation<T, std::void_t<decltype(std::declval<T &>().rotationFromTranslation)>> : std::true_type {};
template <class T, class = void>
struct hasRotationFromTranslationDegrees : std::false_type {};
template <class T>
struct hasRotationFromTranslationDegrees<T, std::void_t<decltype(std::declval<T &>().rotationFromTranslationDegrees)>> : std::true_type {};
static_assert(!hasYaw<odyssey::mcl::SensorModel>::value && hasYawDegrees<odyssey::mcl::SensorModel>::value,
              "SensorModel::yaw is yawDegrees");
static_assert(!hasInitialSigma<odyssey::mcl::Config>::value && hasInitialSigmaDegrees<odyssey::mcl::Config>::value,
              "odyssey::mcl::Config::initialSigmaTheta is initialSigmaThetaDegrees");
static_assert(!hasRoughening<odyssey::mcl::Config>::value && hasRougheningDegrees<odyssey::mcl::Config>::value,
              "odyssey::mcl::Config::rougheningSigmaTheta is rougheningSigmaThetaDegrees");
static_assert(!hasTranslationFromRotation<odyssey::mcl::MotionNoise>::value &&
                  hasTranslationFromRotationDegrees<odyssey::mcl::MotionNoise>::value,
              "MotionNoise::translationFromRotation is translationFromRotationDegrees");
static_assert(!hasRotationFromTranslation<odyssey::mcl::MotionNoise>::value &&
                  hasRotationFromTranslationDegrees<odyssey::mcl::MotionNoise>::value,
              "MotionNoise::rotationFromTranslation is rotationFromTranslationDegrees");

constexpr float kPi = 3.14159265358979323846f;
int failures = 0;

void check(bool condition, const std::string &name) {
    if (!condition) {
        std::cerr << "FAIL: " << name << '\n';
        failures++;
    }
}

void near(float actual, float expected, float tolerance, const std::string &name) {
    check(std::isfinite(actual) && std::fabs(actual - expected) <= tolerance,
          name + " (actual=" + std::to_string(actual) + ", expected=" + std::to_string(expected) +
              ")");
}

odyssey::mcl::Config deterministicConfig(std::size_t particleCount = 100) {
    odyssey::mcl::Config config;
    config.particleCount = particleCount;
    config.randomSeed = 42;
    config.initialSigmaX = 0;
    config.initialSigmaY = 0;
    config.initialSigmaThetaDegrees = 0;
    config.motionNoise = {};
    config.motionNoise.translationFromTranslation = 0;
    config.motionNoise.translationFromRotationDegrees = 0;
    config.motionNoise.rotationFromRotation = 0;
    config.motionNoise.rotationFromTranslationDegrees = 0;
    config.rougheningSigmaX = 0;
    config.rougheningSigmaY = 0;
    config.rougheningSigmaThetaDegrees = 0;
    return config;
}

void testGeometry() {
    using namespace odyssey;
    using namespace odyssey::mcl;
    const FieldModel field = FieldModel::rectangle(-10, 10, -10, 10);
    SensorModel sensor;

    near(expectedRange(Pose(0, 0, 0), sensor, field), 10, 1.0e-4f, "ray intersects vertical wall");
    near(expectedRange(Pose(0, 0, kPi / 2), sensor, field), 10, 1.0e-4f,
         "ray intersects horizontal wall");
    near(expectedRange(Pose(0, 0, kPi / 4), sensor, field), std::sqrt(200.0f), 1.0e-3f,
         "ray intersects corner");

    FieldModel parallel;
    parallel.segments.push_back({-10, 1, 10, 1});
    check(!std::isfinite(expectedRange(Pose(0, 0, 0), sensor, parallel)),
          "parallel ray has no intersection");
    check(!std::isfinite(expectedRange(Pose(0, 0, 1.0e-8f), sensor, parallel)),
          "near-parallel ray is stable");

    sensor.offsetY = 2;
    near(expectedRange(Pose(0, 0, 0), sensor, field), 8, 1.0e-4f,
         "forward mounting offset changes origin");
    sensor.offsetY = 0;
    sensor.offsetX = 2;
    sensor.yawDegrees = -90;
    near(expectedRange(Pose(0, 0, 0), sensor, field), 12, 1.0e-4f,
         "rightward mounting offset and yaw transform");
    near(expectedRange(Pose(0, 0, kPi / 2), sensor, field), 12, 1.0e-4f,
         "robot heading transforms sensor mount");

    // rectangle segments: 0 bottom, 1 right (x = 10, y from -10 up), 2 top, 3 left
    SensorModel plain;
    const RayHit right = castRay(Pose(0, 5, 0), plain, field);
    near(right.range, 10, 1.0e-4f, "hit range");
    check(right.segment == 1, "hit reports the segment it struck");
    near(right.fraction, 0.75f, 1.0e-4f, "hit reports position along the segment");
    const RayHit top = castRay(Pose(-6, 0, kPi / 2), plain, field);
    check(top.segment == 2, "upward ray strikes the top segment");
    near(top.fraction, 0.8f, 1.0e-4f, "top segment runs from +x to -x");
    check(!std::isfinite(castRay(Pose(0, 0, 0), plain, parallel).range), "miss has no range");

    std::vector<SensorModel> sensors(2);
    sensors[1].enabled = false;
    check(checkReading({0, 10, 63}, sensors) == ObservationRejection::NONE, "good reading");
    check(checkReading({5, 10, 63}, sensors) == ObservationRejection::INVALID_INDEX,
          "unknown sensor index");
    check(checkReading({1, 10, 63}, sensors) == ObservationRejection::DISABLED,
          "disabled sensor");
    check(checkReading({0, std::numeric_limits<float>::quiet_NaN(), 63}, sensors) ==
              ObservationRejection::NONFINITE,
          "no-object reading");
    check(checkReading({0, 0.2f, 63}, sensors) == ObservationRejection::OUT_OF_RANGE,
          "reading inside the minimum range");
    check(checkReading({0, 10, 5}, sensors) == ObservationRejection::LOW_CONFIDENCE,
          "low confidence beyond 200 mm");
    check(checkReading({0, 5, 5}, sensors) == ObservationRejection::NONE,
          "confidence ignored below 200 mm");
}

void testSensorYawConvention() {
    using namespace odyssey;
    using namespace odyssey::mcl;
    // an asymmetric box around the origin, so every wall has its own distance
    const FieldModel field = FieldModel::rectangle(-30, 10, -20, 5);
    // facing compass 0 (+y) is math theta pi / 2
    const Pose facingForward(0, 0, kPi / 2);

    SensorModel sensor;
    near(expectedRange(facingForward, sensor, field), 5, 1.0e-4f, "yaw 0 hits the front wall");
    sensor.yawDegrees = 90;
    near(expectedRange(facingForward, sensor, field), 10, 1.0e-4f, "yaw 90 hits the right (+x) wall");
    sensor.yawDegrees = -90;
    near(expectedRange(facingForward, sensor, field), 30, 1.0e-4f, "yaw -90 hits the left (-x) wall");
    sensor.yawDegrees = 270;
    near(expectedRange(facingForward, sensor, field), 30, 1.0e-4f, "yaw 270 is the left wall too");
    sensor.yawDegrees = 180;
    near(expectedRange(facingForward, sensor, field), 20, 1.0e-4f, "yaw 180 hits the back wall");

    sensor.yawDegrees = 90;
    near(sensorYawRadians(sensor), -kPi / 2, 1.0e-6f, "a right sensor is a clockwise math offset");
    sensor.yawDegrees = -90;
    near(sensorYawRadians(sensor), kPi / 2, 1.0e-6f, "a left sensor is a counterclockwise offset");
}

void testConfigUnits() {
    using namespace odyssey;
    using namespace odyssey::mcl;
    const FieldModel field = FieldModel::rectangle(-10, 10, -10, 10);

    // config() hands back the degrees the user passed
    Config config = deterministicConfig(8);
    config.initialSigmaThetaDegrees = 5;
    config.rougheningSigmaThetaDegrees = 0.5f;
    config.motionNoise.translationFromRotationDegrees = 0.1f;
    config.motionNoise.rotationFromTranslationDegrees = 3;
    Filter filter(config, field, {});
    check(filter.config().initialSigmaThetaDegrees == 5 && filter.config().rougheningSigmaThetaDegrees == 0.5f &&
              filter.config().motionNoise.translationFromRotationDegrees == 0.1f &&
              filter.config().motionNoise.rotationFromTranslationDegrees == 3,
          "config() returns the configured degrees unchanged");

    // the spreads are degrees too
    config = deterministicConfig(4000);
    config.initialSigmaThetaDegrees = 5;
    Filter spread(config, field, {});
    spread.initialize(Pose(0, 0, 0));
    near(weightedEstimate(spread.particles()).sigmaTheta, 5 * kPi / 180, 0.005f,
         "initial heading sigma is in degrees");

    config = deterministicConfig(4000);
    config.motionNoise.rotationFromTranslationDegrees = 10; // degrees per inch
    Filter drifting(config, field, {});
    drifting.initialize(Pose(0, 0, 0));
    near(drifting.step({5, 0, 0}, {}).estimate.sigmaTheta, 50 * kPi / 180, 0.04f,
         "heading noise per inch translated is in degrees");

    config = deterministicConfig(4000);
    config.motionNoise.translationFromRotationDegrees = 0.1f; // inches per degree
    Filter swinging(config, field, {});
    swinging.initialize(Pose(0, 0, 0));
    near(std::sqrt(swinging.step({0, 0, kPi / 2}, {}).estimate.varianceX), 9, 0.6f,
         "position noise per degree rotated is in inches");
}

void testAnglesAndEstimate() {
    using namespace odyssey;
    using namespace odyssey::mcl;
    near(wrapAngle(3 * kPi), -kPi, 1.0e-5f, "angle normalization");
    near(shortestAngleDifference(-179 * kPi / 180, 179 * kPi / 180), 2 * kPi / 180, 1.0e-5f,
         "shortest angle through wrap");

    std::vector<Particle> particles{
        {Pose(1, 3, 179 * kPi / 180), 0.5f},
        {Pose(3, 5, -179 * kPi / 180), 0.5f},
    };
    const Estimate estimate = weightedEstimate(particles);
    near(estimate.pose.x, 2, 1.0e-5f, "weighted x mean");
    near(estimate.pose.y, 4, 1.0e-5f, "weighted y mean");
    near(std::fabs(estimate.pose.theta), kPi, 1.0e-4f, "circular heading mean");
}

void testNormalizationAndEss() {
    using namespace odyssey;
    using namespace odyssey::mcl;
    std::vector<float> weights;
    check(normalizeLogWeights({-1000, -1001}, weights), "log weights normalize");
    near(weights[0] + weights[1], 1, 1.0e-6f, "normalized weight sum");
    check(weights[0] > weights[1], "log normalization preserves ordering");

    check(!normalizeLogWeights(
              {-std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()},
              weights),
          "invalid log weights recover");
    near(weights[0], 0.5f, 1.0e-6f, "invalid weights recover uniformly");

    std::vector<Particle> particles{
        {Pose(), 0.25f}, {Pose(), 0.25f}, {Pose(), 0.25f}, {Pose(), 0.25f}};
    near(effectiveSampleSize(particles), 4, 1.0e-5f, "uniform ESS");
    particles[0].weight = 1;
    particles[1].weight = particles[2].weight = particles[3].weight = 0;
    near(effectiveSampleSize(particles), 1, 1.0e-5f, "collapsed ESS");
    particles[0].weight = std::numeric_limits<float>::quiet_NaN();
    near(effectiveSampleSize(particles), 0, 0, "NaN ESS protection");
}

void testPredictionAndInitialization() {
    using namespace odyssey;
    using namespace odyssey::mcl;
    const FieldModel field = FieldModel::rectangle(-20, 20, -20, 20);
    Config config = deterministicConfig(50);
    Filter filter(config, field, {});
    filter.initialize(Pose(1, 2, kPi / 2));
    // facing +y: 4 forward is +y, 2 rightward is +x, applied at the start heading
    StepStatus status = filter.step({4, 2, kPi / 2}, {});
    near(status.estimate.pose.x, 3, 1.0e-4f, "particle motion x");
    near(status.estimate.pose.y, 6, 1.0e-4f, "particle motion y");
    near(std::fabs(status.estimate.pose.theta), kPi, 1.0e-4f, "particle motion heading wraps");

    // driving and turning in one step: particles must land exactly on the
    // next odometry pose, not be rotated by an extra half turn angle
    const Pose before(-3, 5, 0.3f);
    const Pose after(4.5f, 9.25f, 1.45f);
    Filter arcFilter(config, field, {});
    arcFilter.initialize(before);
    status = arcFilter.step(deltaBetween(before, after), {});
    near(status.estimate.pose.x, after.x, 1.0e-4f, "combined turn and drive x");
    near(status.estimate.pose.y, after.y, 1.0e-4f, "combined turn and drive y");
    near(status.estimate.pose.theta, after.theta, 1.0e-5f, "combined turn and drive heading");
    const OdometryDelta wrapped = deltaBetween(Pose(0, 0, 3.0f), Pose(0, 0, -3.0f));
    near(wrapped.theta, 2 * kPi - 6.0f, 1.0e-5f, "delta heading takes the short way");

    config.initialSigmaX = 2;
    config.initialSigmaY = 3;
    config.initialSigmaThetaDegrees = 11.46f; // 0.2 rad
    config.particleCount = 4000;
    Filter spreadFilter(config, field, {});
    spreadFilter.initialize(Pose(5, -4, 0.5f));
    const Estimate spread = weightedEstimate(spreadFilter.particles());
    near(spread.pose.x, 5, 0.12f, "initial x distribution mean");
    near(spread.pose.y, -4, 0.16f, "initial y distribution mean");
    near(spread.pose.theta, 0.5f, 0.02f, "initial heading distribution mean");
    near(std::sqrt(spread.varianceX), 2, 0.12f, "initial x sigma");
    near(std::sqrt(spread.varianceY), 3, 0.16f, "initial y sigma");
}

void testMeasurementsAndResampling() {
    using namespace odyssey;
    using namespace odyssey::mcl;
    const FieldModel field = FieldModel::rectangle(-10, 10, -10, 10);
    SensorModel front;
    SensorModel left;
    left.yawDegrees = -90;
    SensorModel back;
    back.yawDegrees = 180;
    Config config = deterministicConfig(64);
    config.measurement.minimumValidSensors = 2;
    config.measurement.maximumResidualForTrustedHit = 5;
    config.resampleEffectiveSampleSizeRatio = 1.0f;
    Filter filter(config, field, {front, left, back});
    filter.initialize(Pose(0, 0, 0));

    StepStatus status = filter.step({}, {});
    check(!status.measurementAccepted && status.validSensorCount == 0,
          "no valid sensors skips measurement");

    status = filter.step({}, {{0, 10, 63}});
    check(!status.measurementAccepted && status.validSensorCount == 1,
          "single sensor rejected when minimum is two");

    status = filter.step({}, {{0, 10, 63}, {1, 10, 63}});
    check(status.measurementAccepted && status.validSensorCount == 2,
          "multiple consistent sensors accepted");
    check(status.weightsFinite, "measurement weights remain finite");

    status = filter.step({}, {{0, 10, 63}, {1, 10, 63}, {2, 1, 63}});
    check(status.measurementAccepted && status.validSensorCount == 2,
          "one extreme outlier is gated while consistent sensors remain usable");

    status = filter.step({}, {{0, std::numeric_limits<float>::quiet_NaN(), 63}, {1, 10, 0}});
    check(!status.measurementAccepted && status.validSensorCount == 0,
          "invalid and low-confidence readings rejected");

    Config spreadConfig = deterministicConfig(200);
    spreadConfig.initialSigmaX = 4;
    spreadConfig.measurement.minimumValidSensors = 1;
    spreadConfig.measurement.maximumResidualForTrustedHit = 20;
    spreadConfig.resampleEffectiveSampleSizeRatio = 1.0f;
    Filter resampleFilter(spreadConfig, field, {front});
    resampleFilter.initialize(Pose(0, 0, 0));
    status = resampleFilter.step({}, {{0, 10, 63}});
    check(status.measurementAccepted, "single valid sensor can be configured");
    check(status.resampled, "systematic resampling triggers below ESS threshold");
    near(effectiveSampleSize(resampleFilter.particles()), 200, 1.0e-2f,
         "systematic resampling restores uniform weights");
}

} // namespace

int main() {
    testGeometry();
    testSensorYawConvention();
    testConfigUnits();
    testAnglesAndEstimate();
    testNormalizationAndEss();
    testPredictionAndInitialization();
    testMeasurementsAndResampling();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All MCL tests passed\n";
    return EXIT_SUCCESS;
}

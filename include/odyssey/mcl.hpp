#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

#include "odyssey/pose.hpp"

/**
 * Units. Configuration angles (sensor yaw, sigmas, tolerances) are in
 * degrees, like the rest of the user-facing API. Poses and filter state
 * (Particle, Estimate, OdometryDelta, the Pose given to castRay) are in
 * inches and math-frame radians (0 = +x, counterclockwise positive), the
 * same as getPose(true). Each filter converts its configuration once, when
 * it is constructed.
 */
namespace odyssey::mcl {

/** A weighted hypothesis of the robot pose. Angles are math-frame radians. */
struct Particle {
    Pose pose;
    float weight = 0;
};

/** A finite, static field-map segment, in inches. */
struct Segment {
    float x1;
    float y1;
    float x2;
    float y2;
};

/** Static geometry used by distance-sensor raycasts. */
struct FieldModel {
    std::vector<Segment> segments;

    /** Build an axis-aligned perimeter from inside-wall coordinates. */
    static FieldModel rectangle(float minX, float maxX, float minY, float maxY);
};

/** Robot-relative distance-sensor mounting and validity parameters. */
struct SensorModel {
    /** sensor origin rightward from robot center, inches */
    float offsetX = 0;
    /** sensor origin forward from robot center, inches */
    float offsetY = 0;
    /**
     * sensor yaw in compass degrees, clockwise from robot forward: front 0,
     * right 90, back 180, left -90 (270 also works)
     */
    float yawDegrees = 0;
    float minimumRange = 0.8f;
    float maximumRange = 78.0f;
    /** confidence is ignored below confidenceMinimumRange */
    float confidenceMinimumRange = 7.874f;
    int minimumConfidence = 20;
    bool enabled = true;
};

/** One already-sampled distance reading. Range is in inches. */
struct Observation {
    std::size_t sensorIndex = 0;
    float range = 0;
    int confidence = 0;
};

/**
 * Robot-relative motion between two odometry poses: the displacement
 * expressed in the robot frame at the START of the step, plus the heading
 * change. Composing it at the starting heading reproduces the second pose
 * exactly, however much the robot turned in between.
 */
struct OdometryDelta {
    /** displacement along the starting forward axis, inches */
    float forward = 0;
    /** displacement along the starting rightward axis, inches */
    float rightward = 0;
    /** heading change, math radians counterclockwise */
    float theta = 0;
};

/**
 * The sensor's yaw as a math-frame offset: radians counterclockwise from
 * robot forward. Add it to the pose's math-radian theta to get the ray
 * direction. This is the negated, converted yaw, so a sensor facing right
 * (yaw 90) gives -pi/2.
 */
float sensorYawRadians(const SensorModel &sensor);

/** The OdometryDelta that moves `previous` to `current` (math-frame poses). */
OdometryDelta deltaBetween(const Pose &previous, const Pose &current);

struct MotionNoise {
    /** translation sigma per inch translated */
    float translationFromTranslation = 0.025f;
    /** translation sigma in inches per degree rotated */
    float translationFromRotationDegrees = 0.00262f;
    /** rotation sigma per degree rotated (dimensionless: degrees per degree) */
    float rotationFromRotation = 0.04f;
    /** rotation sigma in degrees per inch translated */
    float rotationFromTranslationDegrees = 0.115f;
};

struct MeasurementModel {
    float sigmaHit = 2.5f;
    float hitWeight = 0.90f;
    float randomWeight = 0.10f;
    float minimumLikelihood = 1.0e-6f;
    float maximumResidualForTrustedHit = 18.0f;
    std::size_t minimumValidSensors = 2;
};

/** Filter parameters. All distances are inches and all angles are degrees. */
struct Config {
    std::size_t particleCount = 500;
    std::uint32_t randomSeed = 1;
    float initialSigmaX = 1.0f;
    float initialSigmaY = 1.0f;
    float initialSigmaThetaDegrees = 2.0f;
    MotionNoise motionNoise;
    MeasurementModel measurement;
    float resampleEffectiveSampleSizeRatio = 0.5f;
    float rougheningSigmaX = 0.03f;
    float rougheningSigmaY = 0.03f;
    float rougheningSigmaThetaDegrees = 0.057f;
};

enum class ObservationRejection {
    NONE,
    DISABLED,
    INVALID_INDEX,
    NONFINITE,
    OUT_OF_RANGE,
    LOW_CONFIDENCE,
    NO_MAP_INTERSECTION,
    EXPECTED_OUT_OF_RANGE,
    RESIDUAL_GATE,
    /** the ray meets the wall too far from perpendicular (Kalman filter) */
    OBLIQUE_INCIDENCE,
    /** the ray lands too close to the end of a wall (Kalman filter) */
    NEAR_CORNER
};

struct ObservationResult {
    Observation observation;
    float expectedRange = 0;
    float residual = 0;
    ObservationRejection rejection = ObservationRejection::NONE;
};

struct Estimate {
    Pose pose;
    float varianceX = 0;
    float varianceY = 0;
    /** circular standard deviation, math radians */
    float sigmaTheta = 0;
};

struct StepStatus {
    Estimate estimate;
    float effectiveSampleSize = 0;
    float measurementQuality = 0;
    std::size_t validSensorCount = 0;
    std::size_t raycastCount = 0;
    bool measurementAccepted = false;
    bool weightsFinite = true;
    bool resampled = false;
};

/** Wrap an angle into [-pi, pi). */
float wrapAngle(float angle);

/** Shortest signed math-frame angular difference target - current. */
float shortestAngleDifference(float target, float current);

/** The nearest map segment a sensor ray hits. */
struct RayHit {
    /** distance from the sensor origin, inches; infinity when nothing is hit */
    float range = std::numeric_limits<float>::infinity();
    /** index into FieldModel::segments of the segment that was hit */
    std::size_t segment = 0;
    /** hit position along the segment: 0 at (x1, y1), 1 at (x2, y2) */
    float fraction = 0;
};

/**
 * Cast a sensor's ray from its mounted origin and return the nearest hit.
 * The range is infinity when the sensor is disabled, the pose is not finite,
 * or no positive intersection exists.
 */
RayHit castRay(const Pose &pose, const SensorModel &sensor, const FieldModel &field);

/**
 * Expected sensor-to-map range for a pose, or infinity when no positive
 * intersection exists. The sensor origin includes its mounting offset.
 */
float expectedRange(const Pose &pose, const SensorModel &sensor, const FieldModel &field);

/**
 * Map-independent checks on one reading: a valid, enabled sensor, a finite
 * range inside its limits, and enough confidence where the V5 sensor reports
 * it. Returns NONE when the reading may be compared against the map.
 */
ObservationRejection checkReading(const Observation &observation,
                                  const std::vector<SensorModel> &sensors);

/** Normalize log weights with max-subtraction. Returns false on recovery. */
bool normalizeLogWeights(const std::vector<float> &logWeights,
                         std::vector<float> &normalizedWeights);

float effectiveSampleSize(const std::vector<Particle> &particles);
Estimate weightedEstimate(const std::vector<Particle> &particles);

/** Production particle-filter core with no dependency on PROS or hardware. */
class Filter {
    public:
    Filter(Config config, FieldModel field, std::vector<SensorModel> sensors);

    void setSeed(std::uint32_t seed);
    void initialize(const Pose &mean);
    StepStatus step(const OdometryDelta &delta, const std::vector<Observation> &observations);

    const std::vector<Particle> &particles() const;
    const std::vector<ObservationResult> &observationResults() const;
    /** The configuration as given, in degrees. */
    const Config &config() const;

    /** Deterministic O(N) systematic resampling of the current particles. */
    void systematicResample();

    private:
    Config config_;
    /** config_'s angles converted to the radians the math uses */
    float initialSigmaThetaRadians_ = 0;
    float rougheningSigmaThetaRadians_ = 0;
    float translationFromRotationPerRadian_ = 0;
    float rotationFromTranslationRadians_ = 0;
    FieldModel field_;
    std::vector<SensorModel> sensors_;
    std::vector<Particle> particles_;
    std::vector<Particle> scratch_;
    std::vector<float> logWeights_;
    std::vector<float> normalizedWeights_;
    std::vector<std::size_t> usableObservationIndices_;
    std::vector<ObservationResult> observationResults_;
    std::mt19937 random_;
    Estimate estimate_;

    float gaussian(float sigma);
    void predict(const OdometryDelta &delta);
    bool selectObservations(const std::vector<Observation> &observations, StepStatus &status);
    bool applyMeasurement(StepStatus &status);
};

} // namespace odyssey::mcl

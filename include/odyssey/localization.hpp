#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "odyssey/ekf.hpp"
#include "odyssey/mcl.hpp"
#include "pros/distance.hpp"

namespace odyssey {

/** Which filter fuses odometry with the distance sensors. */
enum class LocalizationEstimator {
    /** particle filter (Monte Carlo localization) */
    MONTE_CARLO,
    /**
     * extended Kalman filter: a few raycasts per update instead of
     * thousands, a smooth deterministic estimate, and explicit uncertainty
     */
    KALMAN
};

enum class LocalizationMode {
    /** no filter work and raw odometry is always returned */
    DISABLED,
    /** run the filter for telemetry while all driving continues on raw odometry */
    SHADOW,
    /** apply only stable, gated corrections through a field-to-odometry transform */
    CORRECTION
};

enum class LocalizationState { UNINITIALIZED, ODOMETRY_ONLY, DEGRADED, TRACKING };

enum class CorrectionRejection {
    NONE,
    DISABLED,
    SHADOW_MODE,
    NO_MEASUREMENT,
    INSUFFICIENT_SENSORS,
    NONFINITE,
    LOW_EFFECTIVE_SAMPLE_SIZE,
    EXCESSIVE_POSITION_SPREAD,
    EXCESSIVE_ANGULAR_SPREAD,
    EXCESSIVE_TRANSLATION_CORRECTION,
    EXCESSIVE_HEADING_CORRECTION,
    ROBOT_MOVING,
    NOT_STABLE,
    ODOMETRY_RESET,
    ODOMETRY_DISCONTINUITY
};

/** A non-owning PROS device plus its robot-relative sensor model. */
struct DistanceSensorConfig {
    pros::Distance *device = nullptr;
    mcl::SensorModel model;
};

/** Gates between the filter estimate and the driving pose, for either estimator. */
struct CorrectionConfig {
    /** readings the filter must have used this update */
    std::size_t minimumValidSensors = 2;
    /** particle filter only: minimum effective sample size / particle count */
    float minimumEffectiveSampleSizeRatio = 0.10f;
    float maximumSigmaX = 3.0f;
    float maximumSigmaY = 3.0f;
    /**
     * angular spread limit, degrees. Not applied to a Kalman filter that
     * leaves heading to odometry (ekf::Config::correctHeading = false)
     */
    float maximumSigmaThetaDegrees = 7.0f;
    float maximumTranslationCorrection = 8.0f;
    /** degrees */
    float maximumHeadingCorrectionDegrees = 10.0f;
    std::size_t stableUpdatesRequired = 3;
    bool requireStationary = true;
    float stationaryTranslationThreshold = 0.35f;
    /** degrees turned per update */
    float stationaryRotationThresholdDegrees = 2.0f;
    float maximumTranslationStep = 0.5f;
    /** degrees per update */
    float maximumHeadingStepDegrees = 1.0f;
    /**
     * Drop a correction this long (ms) after the last accepted update and
     * return to raw odometry. 0 (default) holds the last accepted correction
     * until the pose is reset. Corrections are usually accepted only while
     * stopped, so any expiry makes the driving pose jump back to raw
     * odometry partway through the next motion
     */
    std::uint32_t maximumPoseAgeMs = 0;
};

/** Centralized configuration for the independent localization service. */
struct LocalizationConfig {
    /** which filter to run. MONTE_CARLO keeps existing configurations unchanged */
    LocalizationEstimator estimator = LocalizationEstimator::MONTE_CARLO;
    /** particle filter parameters (MONTE_CARLO) */
    mcl::Config filter;
    /** Kalman filter parameters (KALMAN) */
    ekf::Config kalman;
    /** Default is the centered 140.4-inch V5RC inside-wall perimeter. */
    mcl::FieldModel field = mcl::FieldModel::rectangle(-70.2f, 70.2f, -70.2f, 70.2f);
    std::vector<DistanceSensorConfig> distanceSensors;
    LocalizationMode mode = LocalizationMode::SHADOW;
    std::uint32_t updatePeriodMs = 50;
    /** Reinitialize instead of treating an impossible jump as robot motion. */
    float maximumOdometryDelta = 24.0f;
    /** degrees turned between updates */
    float maximumOdometryRotationDeltaDegrees = 90.0f;
    CorrectionConfig correction;
    /** Retain per-sensor raw/predicted/residual data in the latest status. */
    bool telemetryEnabled = false;
};

struct SensorTelemetry {
    std::int32_t rawRangeMm = 0;
    std::int32_t rawConfidence = 0;
    float rangeInches = 0;
    float predictedRangeInches = 0;
    float residualInches = 0;
    mcl::ObservationRejection rejection = mcl::ObservationRejection::NONE;
};

/**
 * Latest localization snapshot. Poses are inches and compass degrees (0 = +y,
 * clockwise positive), like getPose(false), and every angle is in degrees.
 */
struct LocalizationStatus {
    LocalizationState state = LocalizationState::UNINITIALIZED;
    LocalizationMode mode = LocalizationMode::DISABLED;
    LocalizationEstimator estimator = LocalizationEstimator::MONTE_CARLO;
    Pose odometryPose;
    Pose localizedPose;
    Pose outputPose;
    float odometryToLocalizedDistance = 0;
    /** localized minus odometry heading, compass degrees: positive when the localized pose is clockwise of odometry */
    float odometryToLocalizedHeadingDegrees = 0;
    float varianceX = 0;
    float varianceY = 0;
    /** circular standard deviation of the heading, degrees */
    float sigmaThetaDegrees = 0;
    /** particle filter only; 0 for the Kalman filter */
    float effectiveSampleSize = 0;
    float measurementQuality = 0;
    std::size_t validSensorCount = 0;
    /** particle filter only; 0 for the Kalman filter */
    std::size_t particleCount = 0;
    std::size_t raycastCount = 0;
    bool measurementAccepted = false;
    bool weightsFinite = true;
    bool resampled = false;
    bool correctionAccepted = false;
    CorrectionRejection correctionRejection = CorrectionRejection::DISABLED;
    std::uint32_t timestampMs = 0;
    std::uint32_t lastCorrectionTimestampMs = 0;
    std::uint32_t updatePeriodMs = 0;
    std::uint32_t executionTimeUs = 0;
    float averageExecutionTimeUs = 0;
    std::uint32_t maximumExecutionTimeUs = 0;
    std::vector<SensorTelemetry> sensors;
};

/**
 * Configure localization. Returns false while the service is running, for an
 * empty field, or for a particle filter with no particles.
 */
bool configureLocalization(const LocalizationConfig &config);

/**
 * A copy of the active configuration (field map, sensor devices and mounts,
 * gates), or nullopt before configureLocalization succeeds.
 */
std::optional<LocalizationConfig> getLocalizationConfig();

/** Initialize at raw odometry and start the independent periodic task. */
bool startLocalization();

/**
 * Stop filter updates. Raw odometry immediately becomes the output pose.
 *
 * Waits for an update in progress, so when it returns the service no longer
 * reads the distance sensors (they may be destroyed). The status then reports
 * LocalizationState::UNINITIALIZED with no per-sensor results and raw
 * odometry as every pose, and getLocalizedPose() returns raw odometry,
 * until startLocalization() runs again.
 */
void stopLocalization();

/** Reinitialize the filter at the current raw odometry pose. */
bool resetLocalization();

void setLocalizationMode(LocalizationMode mode);
LocalizationMode getLocalizationMode();

/** Raw odometry, unaffected by localization. */
Pose getOdometryPose(bool radians = false);

/** Latest filter estimate, or raw odometry before initialization. */
Pose getLocalizedPose(bool radians = false);

/** Selected driving pose; corrected only in CORRECTION mode after all gates pass. */
Pose getLocalizationOutputPose(bool radians = false);

LocalizationStatus getLocalizationStatus();

} // namespace odyssey

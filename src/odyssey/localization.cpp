#include "odyssey/localization.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <utility>

#include "localizationinternal.hpp"
#include "odyssey/odometry.hpp"
#include "odyssey/util.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"

namespace odyssey {
namespace {

constexpr float kMillimetersPerInch = 25.4f;
constexpr std::int32_t kNoObjectDistance = 9999;

struct RigidCorrection {
    float x = 0;
    float y = 0;
    float theta = 0;
    bool valid = false;
};

/** What the service needs from either estimator's step. */
struct EstimatorStep {
    mcl::Estimate estimate;
    std::size_t validSensorCount = 0;
    std::size_t raycastCount = 0;
    float measurementQuality = 0;
    bool measurementAccepted = false;
    bool finite = true;
    /** particle filter only */
    float effectiveSampleSize = 0;
    bool resampled = false;
};

LocalizationConfig serviceConfig;
// exactly one estimator exists once configured, chosen by serviceConfig.estimator
mcl::Filter *particleFilter = nullptr;
ekf::Filter *kalmanFilter = nullptr;
pros::Task *localizationTask = nullptr;
pros::Mutex serviceMutex;
pros::Mutex statusMutex;
std::atomic<bool> configured(false);
// bumped (under serviceMutex) by every configureLocalization(); 0 before the first
std::atomic<std::uint32_t> configGeneration(0);
std::atomic<bool> running(false);
std::atomic<LocalizationMode> activeMode(LocalizationMode::DISABLED);
std::atomic<std::uint32_t> activePeriodMs(50);
OdometryState previousOdometry;
RigidCorrection correction;
std::uint32_t correctionTimestampMs = 0;
LocalizationStatus latestStatus;
std::vector<mcl::Observation> observationBuffer;
std::vector<SensorTelemetry> sensorBuffer;
std::size_t stableUpdateCount = 0;
std::uint64_t totalExecutionTimeUs = 0;
std::uint32_t executionCount = 0;
std::uint32_t previousUpdateMs = 0;

bool usingKalman() { return serviceConfig.estimator == LocalizationEstimator::KALMAN; }

/**
 * The angular-spread gate guards heading corrections. A Kalman filter that
 * leaves heading to odometry never changes it, and already folds heading
 * uncertainty into its position covariance, so gating on it there would only
 * switch corrections off as the IMU's uncertainty grows over a session.
 */
bool headingSpreadGated() { return !usingKalman() || serviceConfig.kalman.correctHeading; }

EstimatorStep stepEstimator(const mcl::OdometryDelta &delta, float dtSeconds) {
    EstimatorStep step;
    if (usingKalman()) {
        const ekf::StepStatus status = kalmanFilter->step(delta, observationBuffer, dtSeconds);
        step.estimate = status.estimate;
        step.validSensorCount = status.fusedCount;
        step.raycastCount = status.raycastCount;
        step.measurementQuality = status.measurementQuality;
        step.measurementAccepted = status.fusedCount > 0;
        step.finite = status.finite;
    } else {
        const mcl::StepStatus status = particleFilter->step(delta, observationBuffer);
        step.estimate = status.estimate;
        step.validSensorCount = status.validSensorCount;
        step.raycastCount = status.raycastCount;
        step.measurementQuality = status.measurementQuality;
        step.measurementAccepted = status.measurementAccepted;
        step.finite = status.weightsFinite;
        step.effectiveSampleSize = status.effectiveSampleSize;
        step.resampled = status.resampled;
    }
    return step;
}

const std::vector<mcl::ObservationResult> &estimatorResults() {
    return usingKalman() ? kalmanFilter->observationResults()
                         : particleFilter->observationResults();
}

/** Uncertainty and health checks shared by the correction gate and status. */
bool confidentEstimate(const EstimatorStep &step) {
    const CorrectionConfig &gates = serviceConfig.correction;
    const bool samplesHealthy =
        usingKalman() || step.effectiveSampleSize >= gates.minimumEffectiveSampleSizeRatio *
                                                         serviceConfig.filter.particleCount;
    return step.finite && step.validSensorCount >= gates.minimumValidSensors && samplesHealthy &&
           std::sqrt(step.estimate.varianceX) <= gates.maximumSigmaX &&
           std::sqrt(step.estimate.varianceY) <= gates.maximumSigmaY &&
           (!headingSpreadGated() || step.estimate.sigmaTheta <= degToRad(gates.maximumSigmaThetaDegrees));
}

Pose convertPose(Pose pose, bool radians) {
    if (radians)
        return pose;
    pose.theta = 90.0f - radToDeg(pose.theta);
    return pose;
}

Pose applyCorrection(const Pose &pose, const RigidCorrection &transform) {
    if (!transform.valid)
        return pose;
    const float cosine = std::cos(transform.theta);
    const float sine = std::sin(transform.theta);
    return Pose(cosine * pose.x - sine * pose.y + transform.x,
                sine * pose.x + cosine * pose.y + transform.y,
                mcl::wrapAngle(pose.theta + transform.theta));
}

RigidCorrection correctionFor(const Pose &odometryPose, const Pose &fieldPose) {
    RigidCorrection result;
    result.theta = mcl::shortestAngleDifference(fieldPose.theta, odometryPose.theta);
    const float cosine = std::cos(result.theta);
    const float sine = std::sin(result.theta);
    result.x = fieldPose.x - (cosine * odometryPose.x - sine * odometryPose.y);
    result.y = fieldPose.y - (sine * odometryPose.x + cosine * odometryPose.y);
    result.valid = true;
    return result;
}

/** Whether an accepted correction is still in force at nowMs. */
bool correctionInForce(const RigidCorrection &transform, std::uint32_t timestampMs,
                       std::uint32_t nowMs) {
    const std::uint32_t maximumAge = serviceConfig.correction.maximumPoseAgeMs;
    return transform.valid && (maximumAge == 0 || nowMs - timestampMs <= maximumAge);
}

Pose rawOutputPose(const Pose &rawPose) {
    if (!running.load() || activeMode.load() != LocalizationMode::CORRECTION)
        return rawPose;

    statusMutex.take(TIMEOUT_MAX);
    const RigidCorrection snapshot = correction;
    const std::uint32_t timestampMs = correctionTimestampMs;
    statusMutex.give();
    if (!correctionInForce(snapshot, timestampMs, pros::millis()))
        return rawPose;
    return applyCorrection(rawPose, snapshot);
}

CorrectionRejection evaluateCorrection(const EstimatorStep &step, const mcl::OdometryDelta &delta,
                                       const Pose &rawPose, const Pose &localizedPose) {
    const CorrectionConfig &gates = serviceConfig.correction;
    if (!step.measurementAccepted)
        return CorrectionRejection::NO_MEASUREMENT;
    if (step.validSensorCount < gates.minimumValidSensors)
        return CorrectionRejection::INSUFFICIENT_SENSORS;
    if (!step.finite || !std::isfinite(localizedPose.x) || !std::isfinite(localizedPose.y) ||
        !std::isfinite(localizedPose.theta))
        return CorrectionRejection::NONFINITE;
    if (!usingKalman() && step.effectiveSampleSize < gates.minimumEffectiveSampleSizeRatio *
                                                         serviceConfig.filter.particleCount)
        return CorrectionRejection::LOW_EFFECTIVE_SAMPLE_SIZE;
    if (std::sqrt(step.estimate.varianceX) > gates.maximumSigmaX ||
        std::sqrt(step.estimate.varianceY) > gates.maximumSigmaY)
        return CorrectionRejection::EXCESSIVE_POSITION_SPREAD;
    if (headingSpreadGated() && step.estimate.sigmaTheta > degToRad(gates.maximumSigmaThetaDegrees))
        return CorrectionRejection::EXCESSIVE_ANGULAR_SPREAD;

    const Pose currentOutput = applyCorrection(rawPose, correction);
    if (currentOutput.distance(localizedPose) > gates.maximumTranslationCorrection)
        return CorrectionRejection::EXCESSIVE_TRANSLATION_CORRECTION;
    if (std::fabs(mcl::shortestAngleDifference(localizedPose.theta, currentOutput.theta)) >
        degToRad(gates.maximumHeadingCorrectionDegrees))
        return CorrectionRejection::EXCESSIVE_HEADING_CORRECTION;
    if (gates.requireStationary &&
        (std::hypot(delta.forward, delta.rightward) > gates.stationaryTranslationThreshold ||
         std::fabs(delta.theta) > degToRad(gates.stationaryRotationThresholdDegrees)))
        return CorrectionRejection::ROBOT_MOVING;
    return CorrectionRejection::NONE;
}

void updateCorrection(const Pose &rawPose, const Pose &localizedPose) {
    const Pose currentOutput = applyCorrection(rawPose, correction);
    const float dx = localizedPose.x - currentOutput.x;
    const float dy = localizedPose.y - currentOutput.y;
    const float distance = std::hypot(dx, dy);
    const float scale = distance > serviceConfig.correction.maximumTranslationStep
                            ? serviceConfig.correction.maximumTranslationStep / distance
                            : 1.0f;
    Pose boundedOutput(currentOutput.x + dx * scale, currentOutput.y + dy * scale,
                       currentOutput.theta);
    const float headingError =
        mcl::shortestAngleDifference(localizedPose.theta, currentOutput.theta);
    const float maximumHeadingStep = degToRad(std::fabs(serviceConfig.correction.maximumHeadingStepDegrees));
    boundedOutput.theta = mcl::wrapAngle(
        currentOutput.theta + std::clamp(headingError, -maximumHeadingStep, maximumHeadingStep));
    correction = correctionFor(rawPose, boundedOutput);
}

void initializeAtOdometry(const OdometryState &state) {
    if (particleFilter != nullptr)
        particleFilter->initialize(state.pose);
    if (kalmanFilter != nullptr)
        kalmanFilter->initialize(state.pose);
    previousOdometry = state;
    previousUpdateMs = pros::millis();
    statusMutex.take(TIMEOUT_MAX);
    correction = {};
    correctionTimestampMs = 0;
    statusMutex.give();
    stableUpdateCount = 0;
}

/**
 * The status of a service that has no estimate yet: every pose is raw
 * odometry. Reads the service's config, so the caller holds serviceMutex;
 * publish the result under statusMutex.
 */
LocalizationStatus idleStatus(const Pose &odometryPose) {
    LocalizationStatus idle;
    idle.mode = activeMode.load();
    idle.estimator = serviceConfig.estimator;
    idle.odometryPose = odometryPose;
    idle.localizedPose = odometryPose;
    idle.outputPose = odometryPose;
    idle.particleCount = usingKalman() ? 0 : serviceConfig.filter.particleCount;
    return idle;
}

void localizationUpdate() {
    const std::uint64_t startedUs = pros::micros();
    serviceMutex.take(TIMEOUT_MAX);
    if (!running.load() || (particleFilter == nullptr && kalmanFilter == nullptr)) {
        serviceMutex.give();
        return;
    }

    const OdometryState odometry = getOdometryState();
    const std::uint32_t nowMs = pros::millis();
    float dtSeconds = static_cast<float>(nowMs - previousUpdateMs) / 1000.0f;
    previousUpdateMs = nowMs;
    mcl::OdometryDelta delta = mcl::deltaBetween(previousOdometry.pose, odometry.pose);
    CorrectionRejection forcedRejection = CorrectionRejection::NONE;
    if (odometry.resetGeneration != previousOdometry.resetGeneration) {
        initializeAtOdometry(odometry);
        delta = {};
        dtSeconds = 0;
        forcedRejection = CorrectionRejection::ODOMETRY_RESET;
    } else if (std::hypot(delta.forward, delta.rightward) > serviceConfig.maximumOdometryDelta ||
               std::fabs(delta.theta) > degToRad(serviceConfig.maximumOdometryRotationDeltaDegrees)) {
        initializeAtOdometry(odometry);
        delta = {};
        dtSeconds = 0;
        forcedRejection = CorrectionRejection::ODOMETRY_DISCONTINUITY;
    }
    previousOdometry = odometry;

    for (std::size_t index = 0; index < serviceConfig.distanceSensors.size(); ++index) {
        const DistanceSensorConfig &configuredSensor = serviceConfig.distanceSensors[index];
        std::int32_t rawRange = PROS_ERR;
        std::int32_t rawConfidence = PROS_ERR;
        float rangeInches = std::numeric_limits<float>::quiet_NaN();
        if (configuredSensor.device != nullptr && configuredSensor.model.enabled) {
            rawRange = configuredSensor.device->get();
            rawConfidence = configuredSensor.device->get_confidence();
            const DistanceReading reading = interpretDistance(rawRange);
            if (reading.state == DistanceReading::State::Valid)
                rangeInches = reading.inches;
        }
        observationBuffer[index] = {index, rangeInches, rawConfidence};
        if (serviceConfig.telemetryEnabled)
            sensorBuffer[index] = {
                rawRange, rawConfidence, rangeInches, 0, 0, mcl::ObservationRejection::NONE};
    }

    const EstimatorStep step = stepEstimator(delta, dtSeconds);
    const Pose localizedPose = step.estimate.pose;
    CorrectionRejection rejection = forcedRejection != CorrectionRejection::NONE
                                        ? forcedRejection
                                        : evaluateCorrection(step, delta, odometry.pose, localizedPose);
    if (rejection == CorrectionRejection::NONE)
        stableUpdateCount++;
    else
        stableUpdateCount = 0;

    bool correctionAccepted = false;
    if (activeMode.load() == LocalizationMode::DISABLED) {
        rejection = CorrectionRejection::DISABLED;
    } else if (activeMode.load() == LocalizationMode::SHADOW) {
        rejection = CorrectionRejection::SHADOW_MODE;
    } else if (rejection == CorrectionRejection::NONE) {
        if (stableUpdateCount < serviceConfig.correction.stableUpdatesRequired) {
            rejection = CorrectionRejection::NOT_STABLE;
        } else {
            statusMutex.take(TIMEOUT_MAX);
            updateCorrection(odometry.pose, localizedPose);
            correctionTimestampMs = pros::millis();
            statusMutex.give();
            correctionAccepted = true;
        }
    }

    const std::uint32_t finishedMs = pros::millis();
    const Pose outputPose = activeMode.load() == LocalizationMode::CORRECTION &&
                                    correctionInForce(correction, correctionTimestampMs, finishedMs)
                                ? applyCorrection(odometry.pose, correction)
                                : odometry.pose;
    const std::uint32_t executionUs = static_cast<std::uint32_t>(pros::micros() - startedUs);
    totalExecutionTimeUs += executionUs;
    executionCount++;

    if (serviceConfig.telemetryEnabled) {
        const std::vector<mcl::ObservationResult> &results = estimatorResults();
        for (std::size_t index = 0; index < std::min(results.size(), sensorBuffer.size());
             ++index) {
            sensorBuffer[index].predictedRangeInches = results[index].expectedRange;
            sensorBuffer[index].residualInches = results[index].residual;
            sensorBuffer[index].rejection = results[index].rejection;
        }
    }

    LocalizationStatus next;
    next.mode = activeMode.load();
    next.estimator = serviceConfig.estimator;
    next.state =
        !step.measurementAccepted
            ? LocalizationState::ODOMETRY_ONLY
            : (confidentEstimate(step) ? LocalizationState::TRACKING : LocalizationState::DEGRADED);
    next.odometryPose = odometry.pose;
    next.localizedPose = localizedPose;
    next.outputPose = outputPose;
    next.odometryToLocalizedDistance = odometry.pose.distance(localizedPose);
    // a clockwise-positive difference is the negative of the math-frame one
    next.odometryToLocalizedHeadingDegrees =
        -radToDeg(mcl::shortestAngleDifference(localizedPose.theta, odometry.pose.theta));
    next.varianceX = step.estimate.varianceX;
    next.varianceY = step.estimate.varianceY;
    next.sigmaThetaDegrees = radToDeg(step.estimate.sigmaTheta);
    next.effectiveSampleSize = step.effectiveSampleSize;
    next.measurementQuality = step.measurementQuality;
    next.validSensorCount = step.validSensorCount;
    next.particleCount = usingKalman() ? 0 : serviceConfig.filter.particleCount;
    next.raycastCount = step.raycastCount;
    next.measurementAccepted = step.measurementAccepted;
    next.weightsFinite = step.finite;
    next.resampled = step.resampled;
    next.correctionAccepted = correctionAccepted;
    next.correctionRejection = rejection;
    next.timestampMs = finishedMs;
    next.lastCorrectionTimestampMs = correctionTimestampMs;
    next.updatePeriodMs = activePeriodMs.load();
    next.executionTimeUs = executionUs;
    next.averageExecutionTimeUs =
        static_cast<float>(totalExecutionTimeUs) / static_cast<float>(executionCount);
    next.maximumExecutionTimeUs = std::max(latestStatus.maximumExecutionTimeUs, executionUs);
    statusMutex.take(TIMEOUT_MAX);
    if (serviceConfig.telemetryEnabled) {
        next.sensors.swap(latestStatus.sensors);
        next.sensors.assign(sensorBuffer.begin(), sensorBuffer.end());
    }
    latestStatus = std::move(next);
    statusMutex.give();
    serviceMutex.give();
}

void taskLoop() {
    std::uint32_t previousWake = pros::millis();
    while (true) {
        if (running.load() && activeMode.load() != LocalizationMode::DISABLED)
            localizationUpdate();
        const std::uint32_t period = activePeriodMs.load();
        pros::Task::delay_until(&previousWake, std::max<std::uint32_t>(period, 10));
    }
}

} // namespace

bool configureLocalization(const LocalizationConfig &config) {
    const bool kalman = config.estimator == LocalizationEstimator::KALMAN;
    if (running.load() || (!kalman && config.filter.particleCount == 0) ||
        config.field.segments.empty())
        return false;
    serviceMutex.take(TIMEOUT_MAX);
    // start may have won the lock after the check above; the configuration
    // only ever changes while the service is stopped
    if (running.load()) {
        serviceMutex.give();
        return false;
    }
    std::vector<mcl::SensorModel> models;
    models.reserve(config.distanceSensors.size());
    for (const DistanceSensorConfig &sensor : config.distanceSensors)
        models.push_back(sensor.model);
    delete particleFilter;
    delete kalmanFilter;
    particleFilter = nullptr;
    kalmanFilter = nullptr;
    serviceConfig = config;
    configGeneration.fetch_add(1);
    if (kalman)
        kalmanFilter = new ekf::Filter(config.kalman, config.field, std::move(models));
    else
        particleFilter = new mcl::Filter(config.filter, config.field, std::move(models));
    observationBuffer.resize(config.distanceSensors.size());
    sensorBuffer.resize(config.distanceSensors.size());
    activePeriodMs.store(std::max<std::uint32_t>(config.updatePeriodMs, 10));
    activeMode.store(config.mode);
    // a stopped service's status for the new configuration: the one stop left
    // behind still describes the old one (estimator, particle count)
    LocalizationStatus idle = idleStatus(getOdometryState().pose);
    idle.correctionRejection = CorrectionRejection::DISABLED;
    statusMutex.take(TIMEOUT_MAX);
    latestStatus = std::move(idle);
    statusMutex.give();
    configured.store(true);
    serviceMutex.give();
    return true;
}

std::optional<LocalizationConfig> getLocalizationConfig() {
    std::uint32_t generation = 0;
    return getLocalizationConfigWithGeneration(generation);
}

std::optional<LocalizationConfig> getLocalizationConfigWithGeneration(std::uint32_t &generation) {
    generation = 0;
    if (!configured.load())
        return std::nullopt;
    serviceMutex.take(TIMEOUT_MAX);
    LocalizationConfig copy = serviceConfig;
    generation = configGeneration.load(); // the copy and its generation, under one lock
    serviceMutex.give();
    return copy;
}

std::uint32_t localizationConfigGeneration() { return configGeneration.load(); }

bool startLocalization() {
    if (!configured.load() || running.load())
        return configured.load();
    serviceMutex.take(TIMEOUT_MAX);
    const OdometryState odometry = getOdometryState();
    if (particleFilter != nullptr && serviceConfig.filter.randomSeed == 0)
        particleFilter->setSeed(pros::millis() ^ 0x9e3779b9U);
    initializeAtOdometry(odometry);
    LocalizationStatus idle = idleStatus(odometry.pose);
    if (serviceConfig.telemetryEnabled)
        idle.sensors.resize(serviceConfig.distanceSensors.size());
    statusMutex.take(TIMEOUT_MAX);
    latestStatus = std::move(idle);
    statusMutex.give();
    totalExecutionTimeUs = 0;
    executionCount = 0;
    running.store(true);
    if (localizationTask == nullptr)
        localizationTask = new pros::Task(taskLoop);
    serviceMutex.give();
    return true;
}

void stopLocalization() {
    // serviceMutex waits out an update in progress and makes this a barrier:
    // an update that was queued behind us sees running == false and returns
    // without reading the sensors or publishing a status
    serviceMutex.take(TIMEOUT_MAX);
    running.store(false);
    const Pose odometry = getOdometryState().pose;
    // report a stopped service, not the last live update
    LocalizationStatus idle = idleStatus(odometry);
    idle.correctionRejection = CorrectionRejection::DISABLED;
    statusMutex.take(TIMEOUT_MAX);
    latestStatus = std::move(idle);
    statusMutex.give();
    serviceMutex.give();
}

DistanceReading interpretDistance(std::int32_t rawMillimeters) {
    DistanceReading reading;
    if (rawMillimeters == PROS_ERR) {
        reading.state = DistanceReading::State::Offline;
    } else if (rawMillimeters == kNoObjectDistance || rawMillimeters < 0) {
        reading.state = DistanceReading::State::NoObject;
    } else {
        reading.state = DistanceReading::State::Valid;
        reading.inches = rawMillimeters / kMillimetersPerInch;
    }
    return reading;
}

bool readLocalizationDistances(std::vector<DistanceReading>& readings, std::uint32_t& generation) {
    readings.clear();
    generation = 0;
    serviceMutex.take(TIMEOUT_MAX);
    if (!running.load()) {
        serviceMutex.give();
        return false;
    }
    for (const DistanceSensorConfig &sensor : serviceConfig.distanceSensors)
        readings.push_back(sensor.device != nullptr ? interpretDistance(sensor.device->get())
                                                    : DistanceReading());
    generation = configGeneration.load();
    serviceMutex.give();
    return true;
}

bool resetLocalization() {
    if (!configured.load())
        return false;
    serviceMutex.take(TIMEOUT_MAX);
    const OdometryState odometry = getOdometryState();
    initializeAtOdometry(odometry);
    statusMutex.take(TIMEOUT_MAX);
    latestStatus.state = LocalizationState::UNINITIALIZED;
    latestStatus.odometryPose = odometry.pose;
    latestStatus.localizedPose = odometry.pose;
    latestStatus.outputPose = odometry.pose;
    latestStatus.correctionAccepted = false;
    latestStatus.correctionRejection = CorrectionRejection::ODOMETRY_RESET;
    statusMutex.give();
    serviceMutex.give();
    return true;
}

void setLocalizationMode(LocalizationMode mode) {
    serviceMutex.take(TIMEOUT_MAX);
    const LocalizationMode previousMode = activeMode.load();
    if (mode != previousMode) {
        if (previousMode == LocalizationMode::DISABLED && mode != LocalizationMode::DISABLED &&
            configured.load())
            initializeAtOdometry(getOdometryState());
        statusMutex.take(TIMEOUT_MAX);
        correction = {};
        correctionTimestampMs = 0;
        statusMutex.give();
        stableUpdateCount = 0;
    }
    activeMode.store(mode);
    serviceMutex.give();
}

LocalizationMode getLocalizationMode() { return activeMode.load(); }

Pose getOdometryPose(bool radians) { return getPose(radians); }

Pose getLocalizedPose(bool radians) {
    if (!configured.load())
        return getPose(radians);
    statusMutex.take(TIMEOUT_MAX);
    const LocalizationState state = latestStatus.state;
    const Pose pose = latestStatus.localizedPose;
    statusMutex.give();
    if (state == LocalizationState::UNINITIALIZED)
        return getPose(radians);
    return convertPose(pose, radians);
}

Pose getLocalizationOutputPose(bool radians) {
    const Pose output = rawOutputPose(getPose(true));
    return convertPose(output, radians);
}

LocalizationStatus getLocalizationStatus() {
    statusMutex.take(TIMEOUT_MAX);
    LocalizationStatus snapshot = latestStatus;
    statusMutex.give();
    snapshot.mode = activeMode.load();
    // the service keeps poses in math radians; the status reports compass
    // degrees (the *Degrees fields are stored in degrees already)
    snapshot.odometryPose = convertPose(snapshot.odometryPose, false);
    snapshot.localizedPose = convertPose(snapshot.localizedPose, false);
    snapshot.outputPose = convertPose(snapshot.outputPose, false);
    return snapshot;
}

} // namespace odyssey

#include "odyssey/ekf.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace odyssey::ekf {
namespace {

/** floor on every variance so the covariance stays positive definite */
constexpr double kMinimumVariance = 1.0e-9;
/** below this a time step is too short to turn motion into a velocity */
constexpr double kMinimumVelocityDt = 1.0e-3;

double square(double value) { return value * value; }

bool isFinite(const Pose &pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
}

bool isFinite(const Covariance &matrix) {
    for (const auto &row : matrix)
        for (const double value : row)
            if (!std::isfinite(value))
                return false;
    return true;
}

/** A * P * A^T */
Covariance transform(const Covariance &a, const Covariance &p) {
    Covariance ap{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                ap[i][j] += a[i][k] * p[k][j];
    Covariance result{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                result[i][j] += ap[i][k] * a[j][k];
    return result;
}

/** Remove rounding asymmetry and keep every variance positive. */
void stabilize(Covariance &p) {
    for (int i = 0; i < 3; ++i) {
        for (int j = i + 1; j < 3; ++j) {
            const double mean = 0.5 * (p[i][j] + p[j][i]);
            p[i][j] = mean;
            p[j][i] = mean;
        }
        p[i][i] = std::max(p[i][i], kMinimumVariance);
    }
}

} // namespace

RangeModel linearizeRange(const Pose &pose, const mcl::SensorModel &sensor,
                          const mcl::FieldModel &field) {
    RangeModel model;
    model.hit = mcl::castRay(pose, sensor, field);
    if (!std::isfinite(model.hit.range))
        return model;

    // The ray from origin o along unit direction d meets the wall {q : n.q = c}
    // at range r = (c - n.o) / (n.d). The origin moves with (x, y) and swings
    // around the robot with theta; the direction turns with theta. The wall
    // normal n need not be unit length: it cancels out of every ratio.
    const mcl::Segment &segment = field.segments[model.hit.segment];
    const double segmentX = segment.x2 - segment.x1;
    const double segmentY = segment.y2 - segment.y1;
    const double normalX = -segmentY;
    const double normalY = segmentX;
    const double length = std::hypot(segmentX, segmentY);

    const double cosTheta = std::cos(pose.theta);
    const double sinTheta = std::sin(pose.theta);
    const double rayTheta = pose.theta + sensor.yaw;
    const double directionX = std::cos(rayTheta);
    const double directionY = std::sin(rayTheta);
    const double normalDotDirection = normalX * directionX + normalY * directionY;

    // derivatives with respect to theta of the origin and the direction.
    // origin = (x + offsetY cos + offsetX sin, y + offsetY sin - offsetX cos)
    const double originXByTheta = -sensor.offsetY * sinTheta + sensor.offsetX * cosTheta;
    const double originYByTheta = sensor.offsetY * cosTheta + sensor.offsetX * sinTheta;
    const double normalDotOriginByTheta = normalX * originXByTheta + normalY * originYByTheta;
    const double normalDotDirectionByTheta = -normalX * directionY + normalY * directionX;

    model.jacobian[0] = -normalX / normalDotDirection;
    model.jacobian[1] = -normalY / normalDotDirection;
    model.jacobian[2] =
        -(normalDotOriginByTheta + model.hit.range * normalDotDirectionByTheta) / normalDotDirection;
    model.cosIncidence = static_cast<float>(std::fabs(normalDotDirection) / length);
    model.distanceToSegmentEnd =
        static_cast<float>(std::min(model.hit.fraction, 1.0f - model.hit.fraction) * length);
    return model;
}

Filter::Filter(Config config, mcl::FieldModel field, std::vector<mcl::SensorModel> sensors)
    : config_(config), field_(std::move(field)), sensors_(std::move(sensors)) {
    results_.reserve(sensors_.size());
    initialize(Pose());
}

void Filter::resetCovariance() {
    covariance_ = {};
    covariance_[0][0] = square(config_.initialSigmaX);
    covariance_[1][1] = square(config_.initialSigmaY);
    covariance_[2][2] = square(config_.initialSigmaTheta);
    stabilize(covariance_);
}

void Filter::initialize(const Pose &mean) {
    state_ = Pose(mean.x, mean.y, mcl::wrapAngle(mean.theta));
    resetCovariance();
    velocity_ = {};
    results_.clear();
    longGatedSteps_ = 0;
}

void Filter::predict(const mcl::OdometryDelta &delta, float dtSeconds) {
    // compose the delta at the starting heading: it is the displacement in the
    // robot frame at the start of the step (see mcl::OdometryDelta)
    const double cosTheta = std::cos(state_.theta);
    const double sinTheta = std::sin(state_.theta);
    const double moveX = delta.forward * cosTheta + delta.rightward * sinTheta;
    const double moveY = delta.forward * sinTheta - delta.rightward * cosTheta;
    state_.x += static_cast<float>(moveX);
    state_.y += static_cast<float>(moveY);
    state_.theta = mcl::wrapAngle(state_.theta + delta.theta);

    // F = d(new state) / d(old state): a heading error swings the displacement
    const Covariance motionJacobian{{{1, 0, -moveY}, {0, 1, moveX}, {0, 0, 1}}};
    covariance_ = transform(motionJacobian, covariance_);

    // odometry noise grows with motion. Forward and rightward noise are equal,
    // which is rotation invariant, so it adds straight onto x and y
    const mcl::MotionNoise &noise = config_.motionNoise;
    const double translation = std::hypot(delta.forward, delta.rightward);
    const double rotation = std::fabs(delta.theta);
    const double translationSigma = std::fabs(noise.translationFromTranslation) * translation +
                                    std::fabs(noise.translationFromRotation) * rotation;
    const double rotationSigma = std::fabs(noise.rotationFromRotation) * rotation +
                                 std::fabs(noise.rotationFromTranslation) * translation;
    const double dt = std::isfinite(dtSeconds) ? std::max(0.0, static_cast<double>(dtSeconds)) : 0;
    const double positionWalk = square(config_.positionRandomWalk) * dt;
    covariance_[0][0] += square(translationSigma) + positionWalk;
    covariance_[1][1] += square(translationSigma) + positionWalk;
    covariance_[2][2] += square(rotationSigma) + square(config_.headingRandomWalk) * dt;
    stabilize(covariance_);

    if (dt >= kMinimumVelocityDt)
        velocity_ = {moveX / dt, moveY / dt, delta.theta / dt};
    else
        velocity_ = {};
}

bool Filter::fuse(const mcl::Observation &observation, mcl::ObservationResult &result,
                  StepStatus &status) {
    const mcl::SensorModel &sensor = sensors_[observation.sensorIndex];
    const RangeModel model = linearizeRange(state_, sensor, field_);
    status.raycastCount++;
    result.expectedRange = model.hit.range;
    if (!std::isfinite(model.hit.range)) {
        result.rejection = mcl::ObservationRejection::NO_MAP_INTERSECTION;
        return false;
    }
    result.residual = observation.range - model.hit.range;
    if (model.hit.range > sensor.maximumRange) {
        result.rejection = mcl::ObservationRejection::EXPECTED_OUT_OF_RANGE;
        return false;
    }
    if (model.cosIncidence < std::cos(config_.maximumIncidenceAngle)) {
        result.rejection = mcl::ObservationRejection::OBLIQUE_INCIDENCE;
        return false;
    }
    if (model.distanceToSegmentEnd < config_.cornerMargin) {
        result.rejection = mcl::ObservationRejection::NEAR_CORNER;
        return false;
    }
    if (std::fabs(result.residual) > config_.maximumResidual) {
        result.rejection = mcl::ObservationRejection::RESIDUAL_GATE;
        return false;
    }

    // measurement noise: the sensor's own accuracy, plus how far the range
    // moves during the sensor's latency
    const std::array<double, 3> &h = model.jacobian;
    const double rangeRate = h[0] * velocity_[0] + h[1] * velocity_[1] + h[2] * velocity_[2];
    const double rangeSigma =
        std::max({static_cast<double>(config_.rangeSigmaMinimum),
                  static_cast<double>(config_.rangeSigmaFraction) * model.hit.range, 1.0e-3});
    const double measurementVariance =
        square(rangeSigma) + square(rangeRate * config_.rangeLatency);

    std::array<double, 3> covarianceTimesH{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            covarianceTimesH[i] += covariance_[i][j] * h[j];
    const double innovationVariance = h[0] * covarianceTimesH[0] + h[1] * covarianceTimesH[1] +
                                      h[2] * covarianceTimesH[2] + measurementVariance;
    if (!std::isfinite(innovationVariance) || innovationVariance <= 0) {
        result.rejection = mcl::ObservationRejection::NONFINITE;
        return false;
    }
    if (square(result.residual) / innovationVariance > config_.innovationGate) {
        result.rejection = mcl::ObservationRejection::RESIDUAL_GATE;
        return false;
    }

    std::array<double, 3> gain{};
    for (int i = 0; i < 3; ++i)
        gain[i] = covarianceTimesH[i] / innovationVariance;
    if (!config_.correctHeading)
        gain[2] = 0; // heading stays on odometry; it remains a modeled state

    state_.x += static_cast<float>(gain[0] * result.residual);
    state_.y += static_cast<float>(gain[1] * result.residual);
    state_.theta = mcl::wrapAngle(state_.theta + static_cast<float>(gain[2] * result.residual));

    // Joseph form: P = (I - K H) P (I - K H)^T + K R K^T. Unlike the short
    // form it stays correct for a modified gain (heading zeroed above) and
    // keeps P symmetric positive definite under rounding
    Covariance identityMinusGainH{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            identityMinusGainH[i][j] = (i == j ? 1.0 : 0.0) - gain[i] * h[j];
    covariance_ = transform(identityMinusGainH, covariance_);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            covariance_[i][j] += gain[i] * gain[j] * measurementVariance;
    stabilize(covariance_);

    result.rejection = mcl::ObservationRejection::NONE;
    return true;
}

StepStatus Filter::step(const mcl::OdometryDelta &delta,
                        const std::vector<mcl::Observation> &observations, float dtSeconds) {
    StepStatus status;
    results_.clear();
    if (std::isfinite(delta.forward) && std::isfinite(delta.rightward) &&
        std::isfinite(delta.theta))
        predict(delta, dtSeconds);
    const Pose predicted = state_;

    double qualitySum = 0;
    const double residualScale = config_.maximumResidual > 0 ? config_.maximumResidual : 1.0;
    for (const mcl::Observation &observation : observations) {
        mcl::ObservationResult result;
        result.observation = observation;
        result.rejection = mcl::checkReading(observation, sensors_);
        if (result.rejection == mcl::ObservationRejection::NONE &&
            fuse(observation, result, status)) {
            status.fusedCount++;
            qualitySum += std::max(0.0, 1.0 - std::fabs(result.residual) / residualScale);
        }
        results_.push_back(result);
    }

    // Re-acquire after the estimate jumps further than the gate allows (a
    // collision). Obstacles only shorten readings, so the trigger is a reading
    // gated for being long, confirmed either by an opposing reading gated for
    // being short (the pattern a real pose shift makes) or by nothing fusing
    // at all. A lone long reading while other walls agree is left gated.
    bool gatedLong = false;
    bool gatedShort = false;
    for (const mcl::ObservationResult &result : results_) {
        if (result.rejection != mcl::ObservationRejection::RESIDUAL_GATE ||
            std::fabs(result.residual) > config_.maximumResidual)
            continue;
        gatedLong = gatedLong || result.residual > 0;
        gatedShort = gatedShort || result.residual < 0;
    }
    if (gatedLong && (gatedShort || status.fusedCount == 0))
        longGatedSteps_++;
    else
        longGatedSteps_ = 0;
    if (config_.recoverySteps > 0 && longGatedSteps_ >= config_.recoverySteps) {
        covariance_[0][0] += square(config_.initialSigmaX);
        covariance_[1][1] += square(config_.initialSigmaY);
        if (config_.correctHeading)
            covariance_[2][2] += square(config_.initialSigmaTheta);
        stabilize(covariance_);
        longGatedSteps_ = 0;
        status.reacquiring = true;
    }

    if (!isFinite(state_) || !isFinite(covariance_)) {
        // numerical failure: fall back to the odometry prediction and restart
        // the uncertainty rather than let NaN reach the driving pose
        state_ = predicted;
        resetCovariance();
        status.finite = false;
        status.fusedCount = 0;
        qualitySum = 0;
    }

    status.measurementQuality =
        status.fusedCount > 0 ? static_cast<float>(qualitySum / status.fusedCount) : 0;
    status.estimate = estimate();
    return status;
}

const Pose &Filter::pose() const { return state_; }

const Covariance &Filter::covariance() const { return covariance_; }

mcl::Estimate Filter::estimate() const {
    mcl::Estimate result;
    result.pose = state_;
    result.varianceX = static_cast<float>(covariance_[0][0]);
    result.varianceY = static_cast<float>(covariance_[1][1]);
    result.sigmaTheta = static_cast<float>(std::sqrt(covariance_[2][2]));
    return result;
}

const std::vector<mcl::ObservationResult> &Filter::observationResults() const { return results_; }

const Config &Filter::config() const { return config_; }

} // namespace odyssey::ekf

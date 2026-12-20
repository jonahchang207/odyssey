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
/** gated readings face each other if their position gradients are within 20 degrees of opposite */
constexpr double kFacingCosine = 0.9396926207859084; // cos(20 degrees)
/** facing readings agree on a shift if their estimates differ by under this many sigmas */
constexpr double kShiftAgreementSigmas = 3.0;
/** the shift's normal matrix counts as singular below this fraction of trace^2 (pairs under ~11 degrees apart) */
constexpr double kSingularFraction = 1.0e-2;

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
    // the sensor's own accuracy at this range; also the scale for judging
    // whether two gated readings agree on a shift
    const double rangeSigma =
        std::max({static_cast<double>(config_.rangeSigmaMinimum),
                  static_cast<double>(config_.rangeSigmaFraction) * model.hit.range, 1.0e-3});
    const auto gate = [&]() {
        gated_.push_back({result.residual, model.jacobian[0], model.jacobian[1], rangeSigma});
        result.rejection = mcl::ObservationRejection::RESIDUAL_GATE;
        return false;
    };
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
    if (std::fabs(result.residual) > config_.maximumResidual)
        return gate();

    // measurement noise: the sensor's own accuracy, plus how far the range
    // moves during the sensor's latency
    const std::array<double, 3> &h = model.jacobian;
    const double rangeRate = h[0] * velocity_[0] + h[1] * velocity_[1] + h[2] * velocity_[2];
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
    if (square(result.residual) / innovationVariance > config_.innovationGate)
        return gate();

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

bool Filter::facingShift(const std::vector<GatedReading> &gated, double &shiftX, double &shiftY) {
    // A shift d of the estimate changes a reading's expected range by g . d,
    // and the truth is where expected + g . d = measured, so g . d = residual.
    // A long reading A and a short reading B on facing walls are consistent
    // with one shift when their gradients are nearly opposite and both put the
    // shift the same distance along A's direction u. Each such pair gives the
    // equation u . d = s, with s the mean of the two distances; the shift is
    // the least-squares solution over every pair
    double aXX = 0;
    double aXY = 0;
    double aYY = 0;
    double bX = 0;
    double bY = 0;
    std::size_t pairs = 0;
    for (const GatedReading &a : gated) {
        const double lengthA = std::hypot(a.gradientX, a.gradientY);
        if (a.residual <= 0 || lengthA <= 0)
            continue;
        for (const GatedReading &b : gated) {
            const double lengthB = std::hypot(b.gradientX, b.gradientY);
            if (b.residual >= 0 || lengthB <= 0)
                continue;
            const double facing =
                (a.gradientX * b.gradientX + a.gradientY * b.gradientY) / (lengthA * lengthB);
            if (facing > -kFacingCosine)
                continue;
            const double distanceA = a.residual / lengthA;
            const double distanceB = -b.residual / lengthB;
            if (std::fabs(distanceA - distanceB) >
                kShiftAgreementSigmas * std::hypot(a.sigma, b.sigma))
                continue;
            const double directionX = a.gradientX / lengthA;
            const double directionY = a.gradientY / lengthA;
            const double distance = 0.5 * (distanceA + distanceB);
            aXX += directionX * directionX;
            aXY += directionX * directionY;
            aYY += directionY * directionY;
            bX += distance * directionX;
            bY += distance * directionY;
            pairs++;
        }
    }
    if (pairs == 0)
        return false;

    // when every pair points along one axis the normal matrix is singular and
    // the shift is only known along it: take the minimum-norm solution
    const double trace = aXX + aYY;
    const double determinant = aXX * aYY - aXY * aXY;
    if (determinant > kSingularFraction * trace * trace) {
        shiftX = (aYY * bX - aXY * bY) / determinant;
        shiftY = (aXX * bY - aXY * bX) / determinant;
    } else {
        shiftX = bX / trace;
        shiftY = bY / trace;
    }
    return std::isfinite(shiftX) && std::isfinite(shiftY);
}

StepStatus Filter::step(const mcl::OdometryDelta &delta,
                        const std::vector<mcl::Observation> &observations, float dtSeconds) {
    StepStatus status;
    results_.clear();
    gated_.clear();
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

    // Re-acquire after the estimate ends up further from the truth than the
    // gates allow (a collision). Obstacles only shorten readings, so a pose
    // shift shows as a PAIR of gated readings on facing sensors, one long and
    // one short, that imply the same shift (see facingShift). A step with such
    // a pair counts toward recoverySteps; when the count is reached the
    // estimate moves by the shift and the uncertainty is widened by the
    // initial sigmas so the walls pull it the rest of the way. The jump is not
    // limited by maximumResidual, which widening the covariance could never
    // loosen. Heading is never moved. Without a pair of facing sensors in
    // range, a shift beyond maximumResidual cannot be recovered here: call
    // setPose or resetLocalization.
    // A long reading gated within maximumResidual while nothing at all fused
    // also counts, but only widens the uncertainty: there is nothing to
    // measure a shift with. A lone long reading while other walls agree, such
    // as a person standing just outside the field, counts for nothing.
    double shiftX = 0;
    double shiftY = 0;
    const bool shifted = facingShift(gated_, shiftX, shiftY);
    bool gatedLong = false;
    for (const mcl::ObservationResult &result : results_)
        gatedLong = gatedLong || (result.rejection == mcl::ObservationRejection::RESIDUAL_GATE &&
                                  result.residual > 0 &&
                                  result.residual <= config_.maximumResidual);
    if (shifted || (gatedLong && status.fusedCount == 0))
        longGatedSteps_++;
    else
        longGatedSteps_ = 0;
    if (config_.recoverySteps > 0 && longGatedSteps_ >= config_.recoverySteps) {
        if (shifted) {
            state_.x += static_cast<float>(shiftX);
            state_.y += static_cast<float>(shiftY);
        }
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

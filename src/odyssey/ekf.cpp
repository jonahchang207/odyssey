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
constexpr double kShiftAgreementSigmas = 2.0;
/** sqrt(1/2): two shifts, each the mean of two readings, differ with sigma hypot(a, b) times this */
constexpr double kShiftDifferenceScale = 0.7071067811865476;
/** the shift's normal matrix counts as singular below this fraction of trace^2 (pairs under ~11 degrees apart) */
constexpr double kSingularFraction = 1.0e-2;

/** configuration angles are degrees; the filter math is radians */
constexpr double kRadiansPerDegree = 3.14159265358979323846 / 180.0;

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

/** segment endpoints this close count as touching, inches */
constexpr double kJoinTolerance = 1.0e-3;
/** sin of the angle below which two segments count as parallel */
constexpr double kParallelSine = 1.0e-4;

/**
 * How far the straight wall holding a segment extends beyond one of its ends
 * (direction +1: beyond x2, y2; -1: beyond x1, y1), over collinear segments
 * that meet end to end, in inches.
 */
double wallExtent(const mcl::FieldModel &field, std::size_t index, int direction) {
    const std::vector<mcl::Segment> &segments = field.segments;
    const mcl::Segment &first = segments[index];
    double directionX = first.x2 - first.x1;
    double directionY = first.y2 - first.y1;
    const double firstLength = std::hypot(directionX, directionY);
    double endX = first.x2;
    double endY = first.y2;
    double distance = 0;
    if (direction < 0) {
        directionX = -directionX;
        directionY = -directionY;
        endX = first.x1;
        endY = first.y1;
    }
    if (firstLength <= 0)
        return 0;

    // each step moves to a different segment that starts at the current end
    // and heads onward, so the walk is bounded by the number of segments even
    // if some are duplicated or overlap
    for (std::size_t step = 0; step < segments.size(); ++step) {
        bool continued = false;
        for (const mcl::Segment &next : segments) {
            const double nextX = next.x2 - next.x1;
            const double nextY = next.y2 - next.y1;
            const double nextLength = std::hypot(nextX, nextY);
            if (nextLength <= 0 ||
                std::fabs(directionX * nextY - directionY * nextX) >
                    kParallelSine * firstLength * nextLength)
                continue;
            // which end of `next` touches the current end, and where it goes
            double farX;
            double farY;
            if (std::hypot(next.x1 - endX, next.y1 - endY) <= kJoinTolerance) {
                farX = next.x2;
                farY = next.y2;
            } else if (std::hypot(next.x2 - endX, next.y2 - endY) <= kJoinTolerance) {
                farX = next.x1;
                farY = next.y1;
            } else {
                continue;
            }
            if ((farX - endX) * directionX + (farY - endY) * directionY <= 0)
                continue; // doubles back over the wall: not a continuation
            distance += nextLength;
            endX = farX;
            endY = farY;
            continued = true;
            break;
        }
        if (!continued)
            break;
    }
    return distance;
}


/** The range model at a pose, except for distanceToSegmentEnd (see Filter::distanceToEnd). */
RangeModel linearizeGeometry(const Pose &pose, const mcl::SensorModel &sensor,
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
    const double rayTheta = pose.theta + mcl::sensorYawRadians(sensor);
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
    return model;
}

} // namespace

RangeModel linearizeRange(const Pose &pose, const mcl::SensorModel &sensor,
                          const mcl::FieldModel &field) {
    RangeModel model = linearizeGeometry(pose, sensor, field);
    if (std::isfinite(model.hit.range))
        model.distanceToSegmentEnd = Filter::distanceToEnd(Filter::wallRun(field, model.hit.segment),
                                                           field.segments[model.hit.segment],
                                                           model.hit.fraction);
    return model;
}

Filter::WallRun Filter::wallRun(const mcl::FieldModel &field, std::size_t index) {
    const mcl::Segment &segment = field.segments[index];
    const double segmentX = segment.x2 - segment.x1;
    const double segmentY = segment.y2 - segment.y1;
    const double length = std::hypot(segmentX, segmentY);
    WallRun run;
    run.before = wallExtent(field, index, -1);
    run.after = wallExtent(field, index, 1);
    if (length <= 0)
        return run;

    // a segment at an angle that ends on this wall (a T junction) splits it
    for (const mcl::Segment &other : field.segments) {
        const double otherX = other.x2 - other.x1;
        const double otherY = other.y2 - other.y1;
        const double otherLength = std::hypot(otherX, otherY);
        if (otherLength <= 0 ||
            std::fabs(segmentX * otherY - segmentY * otherX) <= kParallelSine * length * otherLength)
            continue;
        for (const std::pair<double, double> end :
             {std::pair<double, double>(other.x1, other.y1),
              std::pair<double, double>(other.x2, other.y2)}) {
            const double pointX = end.first - segment.x1;
            const double pointY = end.second - segment.y1;
            const double along = (pointX * segmentX + pointY * segmentY) / length;
            const double across = std::fabs(pointX * segmentY - pointY * segmentX) / length;
            if (across <= kJoinTolerance && along >= -run.before - kJoinTolerance &&
                along <= length + run.after + kJoinTolerance)
                run.junctions.push_back(along);
        }
    }
    return run;
}

double Filter::distanceToEnd(const WallRun &run, const mcl::Segment &segment, double fraction) {
    const double length = std::hypot(segment.x2 - segment.x1, segment.y2 - segment.y1);
    const double hit = fraction * length;
    double nearest = std::min((1.0 - fraction) * length + run.after, hit + run.before);
    for (const double junction : run.junctions)
        nearest = std::min(nearest, std::fabs(junction - hit));
    return nearest;
}

Filter::Filter(Config config, mcl::FieldModel field, std::vector<mcl::SensorModel> sensors)
    : config_(config), initialSigmaThetaRadians_(config.initialSigmaThetaDegrees * kRadiansPerDegree),
      headingRandomWalkRadians_(config.headingRandomWalkDegrees * kRadiansPerDegree),
      maximumIncidenceAngleRadians_(config.maximumIncidenceAngleDegrees * kRadiansPerDegree),
      translationFromRotationPerRadian_(config.motionNoise.translationFromRotationDegrees /
                                        kRadiansPerDegree),
      rotationFromTranslationRadians_(config.motionNoise.rotationFromTranslationDegrees *
                                      kRadiansPerDegree),
      field_(std::move(field)), sensors_(std::move(sensors)) {
    results_.reserve(sensors_.size());
    // sized for the worst case so a step never allocates
    gated_.reserve(sensors_.size());
    gatedReadings_.reserve(sensors_.size());
    pairs_.reserve(sensors_.size() * sensors_.size());
    pending_.reserve(sensors_.size() * sensors_.size());
    wallRuns_.reserve(field_.segments.size());
    for (std::size_t index = 0; index < field_.segments.size(); ++index)
        wallRuns_.push_back(wallRun(field_, index));
    initialize(Pose());
}

void Filter::resetCovariance() {
    covariance_ = {};
    covariance_[0][0] = square(config_.initialSigmaX);
    covariance_[1][1] = square(config_.initialSigmaY);
    covariance_[2][2] = square(initialSigmaThetaRadians_);
    stabilize(covariance_);
}

void Filter::initialize(const Pose &mean) {
    state_ = Pose(mean.x, mean.y, mcl::wrapAngle(mean.theta));
    resetCovariance();
    velocity_ = {};
    results_.clear();
    clearWindow();
}

void Filter::clearWindow() {
    longGatedSteps_ = 0;
    window_ = {};
    pending_.clear();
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
                                    std::fabs(translationFromRotationPerRadian_) * rotation;
    const double rotationSigma = std::fabs(noise.rotationFromRotation) * rotation +
                                 std::fabs(rotationFromTranslationRadians_) * translation;
    const double dt = std::isfinite(dtSeconds) ? std::max(0.0, static_cast<double>(dtSeconds)) : 0;
    const double positionWalk = square(config_.positionRandomWalk) * dt;
    covariance_[0][0] += square(translationSigma) + positionWalk;
    covariance_[1][1] += square(translationSigma) + positionWalk;
    covariance_[2][2] += square(rotationSigma) + square(headingRandomWalkRadians_) * dt;
    stabilize(covariance_);

    if (dt >= kMinimumVelocityDt)
        velocity_ = {moveX / dt, moveY / dt, delta.theta / dt};
    else
        velocity_ = {};
}

Filter::Screening Filter::screen(const mcl::Observation &observation) const {
    Screening screening;
    const mcl::SensorModel &sensor = sensors_[observation.sensorIndex];
    screening.model = linearizeGeometry(state_, sensor, field_);
    const RangeModel &model = screening.model;
    if (!std::isfinite(model.hit.range)) {
        screening.rejection = mcl::ObservationRejection::NO_MAP_INTERSECTION;
        return screening;
    }
    screening.residual = observation.range - model.hit.range;
    // the sensor's own accuracy at this range; also the scale for judging
    // whether two gated readings agree on a shift
    screening.rangeSigma =
        std::max({static_cast<double>(config_.rangeSigmaMinimum),
                  static_cast<double>(config_.rangeSigmaFraction) * model.hit.range, 1.0e-3});
    if (model.hit.range > sensor.maximumRange) {
        screening.rejection = mcl::ObservationRejection::EXPECTED_OUT_OF_RANGE;
        return screening;
    }
    if (model.cosIncidence < std::cos(maximumIncidenceAngleRadians_)) {
        screening.rejection = mcl::ObservationRejection::OBLIQUE_INCIDENCE;
        return screening;
    }
    // the corner distance comes after the cheaper gates: it is only needed here
    screening.model.distanceToSegmentEnd = static_cast<float>(
        distanceToEnd(wallRuns_[model.hit.segment], field_.segments[model.hit.segment], model.hit.fraction));
    if (model.distanceToSegmentEnd < config_.cornerMargin) {
        screening.rejection = mcl::ObservationRejection::NEAR_CORNER;
        return screening;
    }
    if (std::fabs(screening.residual) > config_.maximumResidual) {
        screening.rejection = mcl::ObservationRejection::RESIDUAL_GATE;
        return screening;
    }

    // measurement noise: the sensor's own accuracy, plus how far the range
    // moves during the sensor's latency
    const std::array<double, 3> &h = model.jacobian;
    const double rangeRate = h[0] * velocity_[0] + h[1] * velocity_[1] + h[2] * velocity_[2];
    screening.measurementVariance =
        square(screening.rangeSigma) + square(rangeRate * config_.rangeLatency);

    double innovationVariance = screening.measurementVariance;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            innovationVariance += h[i] * covariance_[i][j] * h[j];
    if (!std::isfinite(innovationVariance) || innovationVariance <= 0) {
        screening.rejection = mcl::ObservationRejection::NONFINITE;
        return screening;
    }
    screening.innovationVariance = innovationVariance;
    if (square(screening.residual) / innovationVariance > config_.innovationGate)
        screening.rejection = mcl::ObservationRejection::RESIDUAL_GATE;
    return screening;
}

bool Filter::fuse(const mcl::Observation &observation, mcl::ObservationResult &result,
                  StepStatus &status) {
    const Screening screening = screen(observation);
    status.raycastCount++;
    const RangeModel &model = screening.model;
    result.expectedRange = model.hit.range;
    result.residual = screening.residual;
    result.rejection = screening.rejection;
    if (screening.rejection == mcl::ObservationRejection::RESIDUAL_GATE)
        gated_.push_back(observation);
    if (screening.rejection != mcl::ObservationRejection::NONE)
        return false;

    const std::array<double, 3> &h = model.jacobian;
    const double measurementVariance = screening.measurementVariance;
    const double innovationVariance = screening.innovationVariance;
    std::array<double, 3> covarianceTimesH{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            covarianceTimesH[i] += covariance_[i][j] * h[j];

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

    return true;
}

void Filter::relinearizeGated(StepStatus &status) {
    gatedReadings_.clear();
    for (const mcl::Observation &observation : gated_) {
        const Screening screening = screen(observation);
        status.raycastCount++;
        // a reading the fusions since have pulled inside the innovation gate
        // still counts: it was gated, and the shift is what explains it. Only
        // a reading that no longer meets a wall it can be compared with drops
        if (screening.rejection == mcl::ObservationRejection::RESIDUAL_GATE ||
            screening.rejection == mcl::ObservationRejection::NONE)
            gatedReadings_.push_back({screening.residual, screening.model.jacobian[0],
                                      screening.model.jacobian[1], screening.rangeSigma});
    }
}

void Filter::findFacingPairs(const std::vector<GatedReading> &gated, std::vector<FacingPair> &pairs) {
    // A shift d of the estimate changes a reading's expected range by g . d,
    // and the truth is where expected + g . d = measured, so g . d = residual.
    // A long reading A and a short reading B on facing walls are consistent
    // with one shift when their gradients are nearly opposite and both put the
    // shift the same distance along A's direction u. Each such pair gives the
    // equation u . d = s, with s the mean of the two distances
    pairs.clear();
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
            const double pairSigma = std::hypot(a.sigma, b.sigma);
            if (std::fabs(distanceA - distanceB) > kShiftAgreementSigmas * pairSigma)
                continue;
            // each pair's distance has sigma pairSigma / 2, so two steps'
            // distances differ by more than this only about 5% of the time by
            // noise alone
            pairs.push_back({a.gradientX / lengthA, a.gradientY / lengthA, 0.5 * (distanceA + distanceB),
                             kShiftAgreementSigmas * kShiftDifferenceScale * pairSigma});
        }
    }
}

void Filter::ShiftEquations::add(const FacingPair &pair) {
    xx += pair.directionX * pair.directionX;
    xy += pair.directionX * pair.directionY;
    yy += pair.directionY * pair.directionY;
    bx += pair.distance * pair.directionX;
    by += pair.distance * pair.directionY;
}

bool Filter::ShiftEquations::solve(double &shiftX, double &shiftY) const {
    const double trace = xx + yy;
    if (trace <= 0)
        return false;
    const double determinant = xx * yy - xy * xy;
    if (determinant > kSingularFraction * trace * trace) {
        shiftX = (yy * bx - xy * by) / determinant;
        shiftY = (xx * by - xy * bx) / determinant;
    } else {
        shiftX = bx / trace;
        shiftY = by / trace;
    }
    return std::isfinite(shiftX) && std::isfinite(shiftY);
}

bool Filter::ShiftEquations::determines(double directionX, double directionY) const {
    const double trace = xx + yy;
    if (trace <= 0)
        return false;
    if (xx * yy - xy * xy > kSingularFraction * trace * trace)
        return true;
    // only the principal direction is known: a pair along it can be compared
    const double angle = 0.5 * std::atan2(2 * xy, xx - yy);
    return std::fabs(directionX * std::cos(angle) + directionY * std::sin(angle)) >= kFacingCosine;
}

bool Filter::weighFacingPairs() {
    using Verdict = FacingPair::Verdict;
    if (pairs_.empty())
        return false;
    // within 20 degrees of the same axis, either way round
    const auto alongside = [](const FacingPair &a, const FacingPair &b) {
        return std::fabs(a.directionX * b.directionX + a.directionY * b.directionY) >= kFacingCosine;
    };

    // The shift has to be one steady error: a pair that puts it further along
    // a direction the window has measured than the window does, by more than
    // noise explains (a partner robot driving about), restarts the window.
    // This step's pairs then start the new one, pending
    double windowX = 0;
    double windowY = 0;
    const bool measured = window_.solve(windowX, windowY);
    for (FacingPair &pair : pairs_) {
        pair.verdict = Verdict::NEW;
        if (!measured || !window_.determines(pair.directionX, pair.directionY))
            continue;
        if (std::fabs(pair.directionX * windowX + pair.directionY * windowY - pair.distance) >
            pair.tolerance) {
            clearWindow();
            for (FacingPair &restart : pairs_) {
                restart.verdict = Verdict::NEW;
                if (pending_.size() < pending_.capacity())
                    pending_.push_back(restart);
            }
            return true;
        }
        pair.verdict = Verdict::STEADY;
    }

    // A pair along a direction the window hasn't measured is only evidence
    // once a pair along it from another step agrees: a robot crossing one beam
    // for a step, beside a sensor reading long, must not get into the jump
    for (FacingPair &earlier : pending_)
        earlier.verdict = Verdict::NEW;
    for (FacingPair &pair : pairs_) {
        if (pair.verdict == Verdict::STEADY)
            continue;
        ShiftEquations before;
        for (const FacingPair &earlier : pending_)
            if (alongside(pair, earlier))
                before.add(earlier);
        double beforeX = 0;
        double beforeY = 0;
        if (!before.solve(beforeX, beforeY))
            continue; // nothing along it yet: stays NEW
        const bool agrees = std::fabs(pair.directionX * beforeX + pair.directionY * beforeY -
                                      pair.distance) <= pair.tolerance;
        pair.verdict = agrees ? Verdict::CONFIRMS : Verdict::CONTRADICTS;
        for (FacingPair &earlier : pending_)
            if (alongside(pair, earlier) && earlier.verdict != Verdict::CONTRADICTS)
                earlier.verdict = pair.verdict;
    }
    // an agreement that another of this step's pairs along the same direction
    // contradicted confirms nothing
    for (FacingPair &pair : pairs_)
        if (pair.verdict == Verdict::CONFIRMS)
            for (const FacingPair &earlier : pending_)
                if (alongside(pair, earlier) && earlier.verdict == Verdict::CONTRADICTS)
                    pair.verdict = Verdict::CONTRADICTS;

    // what agreed joins the window; the rest, newest first in line, waits
    bool evidence = false;
    for (const FacingPair &earlier : pending_)
        if (earlier.verdict == Verdict::CONFIRMS)
            window_.add(earlier);
    pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
                                  [](const FacingPair &earlier) {
                                      return earlier.verdict != Verdict::NEW;
                                  }),
                   pending_.end());
    for (const FacingPair &pair : pairs_) {
        if (pair.verdict == Verdict::STEADY || pair.verdict == Verdict::CONFIRMS)
            window_.add(pair);
        else if (pending_.size() < pending_.capacity())
            pending_.push_back(pair);
        evidence = evidence || pair.verdict != Verdict::CONTRADICTS;
    }
    return evidence;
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
    // one short, that imply the same shift (see findFacingPairs). A step with such
    // a pair counts toward recoverySteps; when the count is reached the
    // estimate moves by the shift and the uncertainty is widened by the
    // initial sigmas so the walls pull it the rest of the way. The jump is not
    // limited by maximumResidual, which widening the covariance could never
    // loosen. The gated readings are re-linearized at the final state first
    // (see relinearizeGated), because readings fused later in the step move the
    // state the shift is added to. Heading is never moved. Without a pair of facing sensors in
    // range, a shift beyond maximumResidual cannot be recovered here: call
    // setPose or resetLocalization.
    // A long reading gated within maximumResidual while nothing at all fused
    // also counts, but only widens the uncertainty: there is nothing to
    // measure a shift with. A lone long reading while other walls agree, such
    // as a person standing just outside the field, counts for nothing.
    relinearizeGated(status);
    findFacingPairs(gatedReadings_, pairs_);
    const bool shifted = weighFacingPairs();
    bool gatedLong = false;
    for (const mcl::ObservationResult &result : results_)
        gatedLong = gatedLong || (result.rejection == mcl::ObservationRejection::RESIDUAL_GATE &&
                                  result.residual > 0 &&
                                  result.residual <= config_.maximumResidual);
    if (shifted || (gatedLong && status.fusedCount == 0))
        longGatedSteps_++;
    else
        clearWindow();
    if (config_.recoverySteps > 0 && longGatedSteps_ >= config_.recoverySteps) {
        // the least-squares shift over the window's confirmed pairs, which the
        // stability check kept steady; also when the window ends on a step
        // that only counted a long reading. A pending pair, seen in one step
        // only, never moves the estimate, unless a one-step window was asked
        // for: then there is no second step to wait for
        if (config_.recoverySteps < 2)
            for (const FacingPair &pair : pending_)
                window_.add(pair);
        double shiftX = 0;
        double shiftY = 0;
        if (window_.solve(shiftX, shiftY)) {
            state_.x += static_cast<float>(shiftX);
            state_.y += static_cast<float>(shiftY);
        }
        clearWindow();
        covariance_[0][0] += square(config_.initialSigmaX);
        covariance_[1][1] += square(config_.initialSigmaY);
        if (config_.correctHeading)
            covariance_[2][2] += square(initialSigmaThetaRadians_);
        stabilize(covariance_);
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

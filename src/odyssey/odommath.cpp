#include <cmath>
#include <limits>

#include "odyssey/odommath.hpp"

namespace odyssey {

static constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

float verticalArc(WheelDelta wheel, float deltaTheta) {
    return wheel.distance - wheel.offset * deltaTheta;
}

float horizontalArc(WheelDelta wheel, float deltaTheta) {
    return wheel.distance + wheel.offset * deltaTheta;
}

float verticalPairHeading(WheelDelta first, WheelDelta second) {
    // both wheels see the same forward travel, so the difference is rotation
    return (first.distance - second.distance) / (first.offset - second.offset);
}

float horizontalPairHeading(WheelDelta first, WheelDelta second) {
    // rotation moves a front wheel left, so the sign flips vs vertical wheels
    return (second.distance - first.distance) / (first.offset - second.offset);
}

Pose integrateArc(Pose pose, float forwardArc, float rightwardArc, float deltaTheta) {
    // convert the arcs to straight-line chords. Below 1e-6 rad the chord
    // factor rounds to exactly 1, so skip it rather than divide by ~0
    float localY = forwardArc;   // forward
    float localX = rightwardArc; // rightward
    if (std::fabs(deltaTheta) > 1.0e-6f) {
        const float chordFactor = 2.0f * std::sin(deltaTheta / 2.0f) / deltaTheta;
        localY *= chordFactor;
        localX *= chordFactor;
    }

    // rotate the chord into the field frame at the tick's average heading.
    // forward = (cos, sin), rightward = (sin, -cos)
    const float avgTheta = pose.theta + deltaTheta / 2.0f;
    pose.x += localY * std::cos(avgTheta) + localX * std::sin(avgTheta);
    pose.y += localY * std::sin(avgTheta) - localX * std::cos(avgTheta);
    pose.theta += deltaTheta;
    return pose;
}

float MotorTravel::update(const std::vector<float>& distances) {
    // a motor contributes only if it was readable last call and is now. On
    // the first call that reads any motor, every readable one counts from 0:
    // the encoders were zeroed by reset() (or since power-on), so travel made
    // before this call isn't lost. A motor that only reads later re-baselines,
    // since the total already holds that travel through the others
    float deltaSum = 0;
    int deltaCount = 0;
    bool anyReadable = false;
    for (size_t i = 0; i < distances.size(); i++) {
        if (!std::isfinite(distances[i])) continue;
        anyReadable = true;
        if (!started) {
            deltaSum += distances[i];
            deltaCount++;
        } else if (i < valid.size() && valid[i]) {
            deltaSum += distances[i] - baselines[i];
            deltaCount++;
        }
    }
    if (deltaCount > 0) total += deltaSum / deltaCount;
    if (anyReadable) started = true;

    // store the new baselines. Entries past the end are dropped, new ones
    // start unreadable until they report
    baselines.assign(distances.begin(), distances.end());
    valid.assign(distances.size(), false);
    for (size_t i = 0; i < distances.size(); i++) valid[i] = std::isfinite(distances[i]);

    return anyReadable ? total : std::numeric_limits<float>::quiet_NaN();
}

bool MotorTravel::wasReadable(std::size_t motor) const {
    return motor < valid.size() && valid[motor];
}

void MotorTravel::reset() {
    total = 0;
    baselines.clear();
    valid.clear();
    started = false;
}

ImuHeading::ImuHeading(std::uint32_t maximumGapMs, float maximumRateDegPerSec,
                       float slackDegrees, std::uint32_t sampleAllowanceMs)
    : maximumGapMs(maximumGapMs),
      maximumRateDegPerSec(maximumRateDegPerSec),
      slackDegrees(slackDegrees),
      sampleAllowanceMs(sampleAllowanceMs) {}

std::optional<float> ImuHeading::update(double rotationDegrees, std::uint32_t timeMs) {
    if (!std::isfinite(rotationDegrees)) {
        if (valid) failing = true;
        return std::nullopt;
    }

    const auto rebaseline = [&]() {
        baseline = rotationDegrees;
        baselineTimeMs = timeMs;
        valid = true;
        failing = false;
        fallbackSum = 0;
    };
    if (!valid) {
        rebaseline();
        return std::nullopt;
    }

    // unsigned subtraction stays correct across a clock wrap
    const std::uint32_t elapsed = timeMs - baselineTimeMs;
    const double raw = rotationDegrees - baseline;
    // a gap this long means the IMU rebooted. A change faster than the gyro
    // can measure means it was reset or tared, whatever the gap. The IMU
    // samples on its own clock, so a tick can hold more rotation than its
    // length suggests: credit the sample period on top of the elapsed time
    const bool tooLong = failing && elapsed > maximumGapMs;
    const bool tooFast =
        std::fabs(raw) > maximumRateDegPerSec * (elapsed + sampleAllowanceMs) / 1000.0 + slackDegrees;
    if (tooLong || tooFast) {
        rebaseline();
        return std::nullopt;
    }

    // IMU rotation is clockwise positive; internal theta is CCW. Whatever
    // the caller already applied from a fallback during the gap is removed
    const double result = -raw * kDegToRad - fallbackSum;
    baseline = rotationDegrees;
    baselineTimeMs = timeMs;
    failing = false;
    fallbackSum = 0;
    return static_cast<float>(result);
}

void ImuHeading::fallbackApplied(float deltaTheta) {
    if (valid && failing) fallbackSum += deltaTheta;
}

void ImuHeading::reset() {
    valid = false;
    failing = false;
    fallbackSum = 0;
}

} // namespace odyssey

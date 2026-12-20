#include <cmath>

#include "odyssey/odommath.hpp"

namespace odyssey {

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

} // namespace odyssey

#pragma once

#include "odyssey/pose.hpp"

namespace odyssey {

/**
 * @brief One tracking wheel's travel over a single odometry tick
 *
 * Pure data with no hardware dependency, so the tracking math can be tested
 * on a computer. See docs/explanation/odometry-math.md for the derivation.
 */
struct WheelDelta {
        /** distance the wheel rolled this tick, inches */
        float distance = 0;
        /**
         * signed offset from the tracking center, inches. Same convention as
         * TrackingWheel: vertical negative = left, horizontal negative = behind
         */
        float offset = 0;
};

/**
 * @brief Forward arc traveled by the tracking center, from a vertical wheel
 *
 * Under counterclockwise rotation a vertical wheel at rightward offset s
 * rolls forward by s * deltaTheta even if the robot doesn't translate, so
 * that component is removed.
 *
 * @param deltaTheta heading change this tick, math radians (CCW positive)
 */
float verticalArc(WheelDelta wheel, float deltaTheta);

/**
 * @brief Rightward arc traveled by the tracking center, from a horizontal
 * wheel
 *
 * Under counterclockwise rotation a horizontal wheel at forward offset s
 * rolls left by s * deltaTheta, so that component is added back.
 *
 * @param deltaTheta heading change this tick, math radians (CCW positive)
 */
float horizontalArc(WheelDelta wheel, float deltaTheta);

/**
 * @brief Heading change from two parallel vertical wheels, math radians
 *
 * The wheels' offsets must differ.
 */
float verticalPairHeading(WheelDelta first, WheelDelta second);

/**
 * @brief Heading change from two parallel horizontal wheels, math radians
 *
 * The wheels' offsets must differ.
 */
float horizontalPairHeading(WheelDelta first, WheelDelta second);

/**
 * @brief Advance a pose along one tick of motion
 *
 * Models the tick as a constant-curvature arc: the chord of the arc,
 * rotated to the tick's average heading. This is exact whenever the robot's
 * velocity in its own frame is constant over the tick.
 *
 * @param pose pose at the start of the tick, theta in math radians
 * @param forwardArc forward arc length of the tracking center, inches
 * @param rightwardArc rightward arc length of the tracking center, inches
 * @param deltaTheta heading change, math radians (CCW positive)
 * @return the pose at the end of the tick
 */
Pose integrateArc(Pose pose, float forwardArc, float rightwardArc, float deltaTheta);

} // namespace odyssey

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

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

/**
 * @brief Turns several motors' absolute wheel distances into one continuous
 * distance
 *
 * Averaging absolute positions jumps whenever the set of readable motors
 * changes: a motor that loses power and reconnects restarts its count, which
 * drags the average backwards even though every reading is finite. This
 * class averages each motor's change since the previous call instead, so a
 * motor dropping out or returning can't move the total.
 *
 * Pure data with no hardware dependency, so it can be tested on a computer.
 */
class MotorTravel {
    public:
        /**
         * @brief Add this tick's travel and return the running total
         *
         * Each motor that was readable on the previous call and is readable
         * now contributes its change in distance; the mean of those changes is
         * added to the total. A motor that comes back after being unreadable
         * only sets a new baseline, and contributes from its next call. On
         * the first call after construction or reset() that reads any motor,
         * each readable motor counts from 0 (its encoder was just zeroed), so
         * travel before that call isn't lost; one that only reads later sets
         * a baseline like a returning motor.
         *
         * @param distances each motor's absolute wheel distance, inches. NaN
         *        marks a motor that can't be read. The size may change
         *        between calls; new entries start unreadable
         * @return the accumulated distance, inches, or NaN if no motor was
         *         readable this call
         */
        float update(const std::vector<float>& distances);

        /**
         * @brief Whether a motor was readable on the previous update() call
         *
         * A motor that is not readable now but reads finite next call is
         * "returning": it only sets a new baseline.
         *
         * @param motor index into the vector passed to update()
         * @return false for an index the last call didn't have, or after
         *         reset()
         */
        bool wasReadable(std::size_t motor) const;

        /**
         * @brief Set the total to 0 and forget every baseline; call it when the
         * encoders are zeroed
         */
        void reset();

    private:
        std::vector<float> baselines;
        std::vector<bool> valid;
        float total = 0;
        /** whether a call since construction or reset() has read any motor */
        bool started = false;
};

/**
 * @brief Heading change from an IMU, tolerant of brief read failures
 *
 * A V5 IMU that loses power reboots, recalibrates (reads fail for about 2
 * seconds) and restarts its rotation at 0, so differencing across a long gap
 * is wrong. A single failed read is different: the IMU kept running, and the
 * rotation it measured is still in the next good reading. This class tells
 * the two apart:
 *
 *  - a short gap is bridged, so the rotation that happened during it is
 *    returned by the first good read and none is lost
 *  - a long gap, or a change faster than the sensor can measure (which
 *    means a reset or tare), is treated as a reset: the reading only sets a
 *    new baseline
 *  - if the caller applied a fallback heading (e.g. from a pair of wheels)
 *    during a bridged gap, it is subtracted from the recovered rotation so
 *    nothing is counted twice
 *
 * Pure data with no hardware dependency, so it can be tested on a computer.
 */
class ImuHeading {
    public:
        /**
         * @param maximumGapMs longest failure that is bridged, milliseconds.
         *        Longer is assumed to be a reboot
         * @param maximumRateDegPerSec fastest rotation the sensor can
         *        measure. The V5 IMU's gyro is full scale at 1000 deg/s
         * @param slackDegrees tolerance added to the rate check, degrees
         * @param sampleAllowanceMs extra time credited to the rate check,
         *        milliseconds. The IMU produces samples on its own ~10 ms
         *        clock, not in step with the odometry loop, so one tick can
         *        hold two samples' worth of rotation. The default is two
         *        sample periods
         */
        explicit ImuHeading(std::uint32_t maximumGapMs = 100, float maximumRateDegPerSec = 1000,
                            float slackDegrees = 1, std::uint32_t sampleAllowanceMs = 20);

        /**
         * @brief Heading change since the previous call
         *
         * @param rotationDegrees IMU rotation, degrees clockwise positive.
         *        Non-finite means the read failed
         * @param timeMs a millisecond clock. Wrap-around is handled
         * @return the heading change to apply this tick, math radians (CCW
         *         positive), or nullopt if the IMU can't supply one (the
         *         caller should use its fallback)
         */
        std::optional<float> update(double rotationDegrees, std::uint32_t timeMs);

        /**
         * @brief Report a heading change the caller applied from a fallback
         * while update() returned nothing
         *
         * Only counts while a read failure is being bridged. Heading applied
         * on a tick that re-baselined happened before the new baseline, so it
         * is ignored.
         *
         * @param deltaTheta heading applied, math radians (CCW positive)
         */
        void fallbackApplied(float deltaTheta);

        /**
         * @brief Forget the baseline so the next good read only re-baselines
         */
        void reset();

    private:
        std::uint32_t maximumGapMs;
        float maximumRateDegPerSec;
        float slackDegrees;
        std::uint32_t sampleAllowanceMs;

        double baseline = 0;
        std::uint32_t baselineTimeMs = 0;
        bool valid = false;
        bool failing = false;   // a read failed since the last good one
        double fallbackSum = 0; // fallback heading applied while failing, math radians
};

} // namespace odyssey

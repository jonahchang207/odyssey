#include <cmath>
#include <vector>

#include "odyssey/odometry.hpp"
#include "odyssey/odommath.hpp"
#include "odyssey/util.hpp"
#include "pros/rtos.hpp"

// ----------------------------------------------------------------------------
// Arc-based odometry, as described in the 5225A "Introduction to Position
// Tracking" document and used (in spirit) by LemLib.
//
// Internal conventions (see docs/explanation/odometry-math.md):
//  - theta is in standard math radians: 0 = +x, counterclockwise positive
//  - vertical wheel offsets:   negative = left of center, positive = right
//  - horizontal wheel offsets: negative = behind center,  positive = in front
//
// Each 10ms tick:
//  1. read sensor deltas
//  2. find the heading change (IMU preferred, wheel difference as fallback)
//  3. remove the rotation component from each wheel delta to get the robot's
//     local translation, modeled as an arc chord
//  4. rotate the local translation into the field frame at the average
//     heading of the tick and accumulate
//
// The hardware-free math for steps 2-4 lives in odommath.cpp so it can be
// tested on a computer (tests/odometry_tests.cpp).
// ----------------------------------------------------------------------------

namespace odyssey {

static OdomSensors odomSensors = {nullptr, nullptr, nullptr, nullptr, nullptr};
// default pose: origin, facing compass 0 (+y), which is pi/2 in math radians
static Pose odomPose(0, 0, M_PI_2);
static std::uint32_t resetGeneration = 0;

static float prevVertical1 = 0;
static float prevVertical2 = 0;
static float prevHorizontal1 = 0;
static float prevHorizontal2 = 0;
static float prevImuRotation = 0;

static pros::Task* trackingTask = nullptr;
static pros::Mutex poseMutex;

void setSensors(OdomSensors sensors) { odomSensors = sensors; }

Pose getPose(bool radians) {
    poseMutex.take(TIMEOUT_MAX);
    const Pose pose = odomPose;
    poseMutex.give();
    if (radians) return pose;
    return Pose(pose.x, pose.y, 90.0f - radToDeg(pose.theta));
}

OdometryState getOdometryState() {
    poseMutex.take(TIMEOUT_MAX);
    const OdometryState state{odomPose, resetGeneration};
    poseMutex.give();
    return state;
}

void setPose(Pose pose, bool radians) {
    const float theta = radians ? pose.theta : degToRad(90.0f - pose.theta);
    poseMutex.take(TIMEOUT_MAX);
    odomPose = Pose(pose.x, pose.y, theta);
    resetGeneration++;
    poseMutex.give();
}

/**
 * @brief Re-read all sensors so the next update starts from a clean baseline
 */
static void resetBaselines() {
    prevVertical1 = odomSensors.vertical1 ? odomSensors.vertical1->getDistanceTraveled() : 0;
    prevVertical2 = odomSensors.vertical2 ? odomSensors.vertical2->getDistanceTraveled() : 0;
    prevHorizontal1 = odomSensors.horizontal1 ? odomSensors.horizontal1->getDistanceTraveled() : 0;
    prevHorizontal2 = odomSensors.horizontal2 ? odomSensors.horizontal2->getDistanceTraveled() : 0;
    if (odomSensors.imu) {
        const double rotation = odomSensors.imu->get_rotation();
        prevImuRotation = std::isfinite(rotation) ? rotation : 0;
    }
}

void update() {
    // 1. read sensors and compute deltas
    const float vertical1 = odomSensors.vertical1 ? odomSensors.vertical1->getDistanceTraveled() : 0;
    const float vertical2 = odomSensors.vertical2 ? odomSensors.vertical2->getDistanceTraveled() : 0;
    const float horizontal1 =
        odomSensors.horizontal1 ? odomSensors.horizontal1->getDistanceTraveled() : 0;
    const float horizontal2 =
        odomSensors.horizontal2 ? odomSensors.horizontal2->getDistanceTraveled() : 0;

    const float deltaVertical1 = vertical1 - prevVertical1;
    const float deltaVertical2 = vertical2 - prevVertical2;
    const float deltaHorizontal1 = horizontal1 - prevHorizontal1;
    const float deltaHorizontal2 = horizontal2 - prevHorizontal2;
    prevVertical1 = vertical1;
    prevVertical2 = vertical2;
    prevHorizontal1 = horizontal1;
    prevHorizontal2 = horizontal2;

    // 2. heading change. IMU is preferred; if it is missing or returns an
    // error this tick, fall back to the difference between parallel wheels
    float deltaTheta = 0;
    bool headingFound = false;
    if (odomSensors.imu) {
        const double imuRotation = odomSensors.imu->get_rotation();
        if (std::isfinite(imuRotation)) {
            // IMU rotation is clockwise positive; internal theta is CCW positive
            deltaTheta = -degToRad(imuRotation - prevImuRotation);
            prevImuRotation = imuRotation;
            headingFound = true;
        }
    }
    const WheelDelta v1{deltaVertical1,
                        odomSensors.vertical1 ? odomSensors.vertical1->getOffset() : 0};
    const WheelDelta v2{deltaVertical2,
                        odomSensors.vertical2 ? odomSensors.vertical2->getOffset() : 0};
    const WheelDelta h1{deltaHorizontal1,
                        odomSensors.horizontal1 ? odomSensors.horizontal1->getOffset() : 0};
    const WheelDelta h2{deltaHorizontal2,
                        odomSensors.horizontal2 ? odomSensors.horizontal2->getOffset() : 0};
    if (!headingFound && odomSensors.vertical1 && odomSensors.vertical2 &&
        v1.offset != v2.offset) {
        deltaTheta = verticalPairHeading(v1, v2);
        headingFound = true;
    }
    if (!headingFound && odomSensors.horizontal1 && odomSensors.horizontal2 &&
        h1.offset != h2.offset) {
        deltaTheta = horizontalPairHeading(h1, h2);
        headingFound = true;
    }
    // if no heading source exists at all, deltaTheta stays 0 and tracking is
    // translation-only

    // 3. local translation arcs. A wheel's reading includes the distance it
    // swept while the robot rotated, so remove the rotation component
    std::vector<float> forwardEstimates;
    if (odomSensors.vertical1) forwardEstimates.push_back(verticalArc(v1, deltaTheta));
    if (odomSensors.vertical2) forwardEstimates.push_back(verticalArc(v2, deltaTheta));
    const float forwardArc = avg(forwardEstimates);

    std::vector<float> rightwardEstimates;
    if (odomSensors.horizontal1) rightwardEstimates.push_back(horizontalArc(h1, deltaTheta));
    if (odomSensors.horizontal2) rightwardEstimates.push_back(horizontalArc(h2, deltaTheta));
    const float rightwardArc = avg(rightwardEstimates);

    // 4. convert the arcs to a chord, rotate it into the field frame at the
    // tick's average heading, and accumulate
    poseMutex.take(TIMEOUT_MAX);
    odomPose = integrateArc(odomPose, forwardArc, rightwardArc, deltaTheta);
    poseMutex.give();
}

void initOdometry() {
    resetBaselines();
    if (trackingTask == nullptr) {
        trackingTask = new pros::Task([]() {
            while (true) {
                update();
                pros::delay(10);
            }
        });
    }
}

} // namespace odyssey

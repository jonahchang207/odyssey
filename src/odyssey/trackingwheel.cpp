#include <cmath>
#include <limits>

#include "odyssey/trackingwheel.hpp"
#include "pros/error.h"
#include "pros/rtos.hpp"

namespace odyssey {

// returned when a sensor can't be read, so an unplugged sensor's PROS_ERR
// (INT32_MAX) is never mistaken for ~400,000 inches of travel
static constexpr float READ_FAILED = std::numeric_limits<float>::quiet_NaN();

// guards every drive-motor wheel's MotorTravel. The odometry task and a user
// task (telemetry, reset) can both reach it. File scope so TrackingWheel
// stays copyable; contention is rare and the sections are short
static pros::Mutex motorTravelMutex;

TrackingWheel::TrackingWheel(pros::Rotation* encoder, float wheelDiameter, float offset,
                             float gearRatio)
    : type(Type::ROTATION),
      rotation(encoder),
      diameter(wheelDiameter),
      offset(offset),
      gearRatio(gearRatio) {}

TrackingWheel::TrackingWheel(pros::adi::Encoder* encoder, float wheelDiameter, float offset,
                             float gearRatio)
    : type(Type::ADI_ENCODER),
      adiEncoder(encoder),
      diameter(wheelDiameter),
      offset(offset),
      gearRatio(gearRatio) {}

TrackingWheel::TrackingWheel(pros::MotorGroup* motors, float wheelDiameter, float offset,
                             float driveRpm)
    : type(Type::MOTOR),
      motors(motors),
      diameter(wheelDiameter),
      offset(offset),
      gearRatio(1),
      rpm(driveRpm) {
    // measure motor position in rotations so the math below is simple
    motors->set_encoder_units_all(pros::v5::MotorUnits::rotations);
}

void TrackingWheel::reset() {
    switch (type) {
        case Type::ROTATION: rotation->reset_position(); break;
        case Type::ADI_ENCODER: adiEncoder->reset(); break;
        case Type::MOTOR:
            // under the lock, so a tick in another task can't read positions
            // from before the tare and baseline them after the reset
            motorTravelMutex.take(TIMEOUT_MAX);
            motors->tare_position_all();
            motorTravel.reset();
            motorTravelMutex.give();
            break;
    }
}

float TrackingWheel::getDistanceTraveled() {
    const float circumference = diameter * static_cast<float>(M_PI);
    switch (type) {
        case Type::ROTATION: {
            // get_position returns centidegrees, or PROS_ERR if the sensor
            // can't be read (e.g. a loose cable)
            const std::int32_t position = rotation->get_position();
            if (position == PROS_ERR) return READ_FAILED;
            return (position / 36000.0f) * gearRatio * circumference;
        }
        case Type::ADI_ENCODER: {
            // get_value returns degrees, or PROS_ERR on failure
            const std::int32_t position = adiEncoder->get_value();
            if (position == PROS_ERR) return READ_FAILED;
            return (position / 360.0f) * gearRatio * circumference;
        }
        case Type::MOTOR: {
            // convert each motor to wheel distance, accounting for each
            // motor's cartridge so mixed cartridges still work. Averaging
            // absolute positions jumps when a motor drops out or restarts, so
            // MotorTravel averages each motor's change instead.
            // A call from any task advances the baselines, which is fine:
            // MotorTravel's total keeps every change whoever makes the call.
            // The reads are inside the lock too: a reading taken before
            // another task re-sets a motor's units or tares the wheel would
            // become a baseline in the wrong units or from before the tare.
            // They only copy the brain's cached motor state, so it is brief
            motorTravelMutex.take(TIMEOUT_MAX);
            const std::vector<double> positions = motors->get_position_all();
            const std::vector<pros::v5::MotorGears> gearsets = motors->get_gearing_all();
            std::vector<float> distances(positions.size(), READ_FAILED);
            for (size_t i = 0; i < positions.size(); i++) {
                // a PROS_ERR_F position or an invalid gearset is a failed read
                const bool readable = std::isfinite(positions.at(i)) && i < gearsets.size() &&
                                      gearsets.at(i) != pros::v5::MotorGears::invalid;
                if (!readable) continue;
                const auto motor = static_cast<std::uint8_t>(i);
                if (!motorTravel.wasReadable(i) &&
                    motors->get_encoder_units(motor) != pros::v5::MotorUnits::rotations) {
                    // a motor that lost power may have forgotten the units
                    // set in the constructor. Fix them and skip this tick, so
                    // its baseline is taken in the right units. With the
                    // right units a returning motor is used right away: it
                    // only sets its baseline
                    motors->set_encoder_units(pros::v5::MotorUnits::rotations, motor);
                    continue;
                }
                float cartridgeRpm;
                switch (gearsets.at(i)) {
                    case pros::v5::MotorGears::red: cartridgeRpm = 100; break;
                    case pros::v5::MotorGears::green: cartridgeRpm = 200; break;
                    case pros::v5::MotorGears::blue: cartridgeRpm = 600; break;
                    default: cartridgeRpm = 200; break;
                }
                // wheel revolutions = motor revolutions * external ratio
                distances.at(i) =
                    static_cast<float>(positions.at(i)) * (rpm / cartridgeRpm) * circumference;
            }
            const float total = motorTravel.update(distances);
            motorTravelMutex.give();
            return total;
        }
    }
    return READ_FAILED;
}

float TrackingWheel::getOffset() const { return offset; }

} // namespace odyssey

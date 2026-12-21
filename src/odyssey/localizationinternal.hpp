#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "odyssey/localization.hpp"

// Internal to the library (not shipped in the template). What the dashboard
// may ask of the localization service without touching the configured
// pros::Distance pointers itself: those are non-owning and only guaranteed
// alive while the service runs.

namespace odyssey {

/** one distance sensor's raw reading, interpreted */
struct DistanceReading {
        enum class State {
            /** no device, or the sensor can't be read */
            Offline,
            /** nothing within the sensor's range */
            NoObject,
            Valid
        };
        State state = State::Offline;
        /** only meaningful when Valid */
        float inches = 0;
};

/** interpret a raw pros::Distance::get() value (mm; PROS_ERR, 9999 and negatives are not distances) */
DistanceReading interpretDistance(std::int32_t rawMillimeters);

/**
 * @brief A copy of the active configuration with the generation it belongs to
 *
 * Both are read under one lock, so they always match. The generation counts
 * the successful configureLocalization() calls (0 before the first), which can
 * only happen while the service is stopped: a reading or status that comes
 * with the same generation was taken under exactly this configuration.
 *
 * @param generation set to the configuration's generation (0 when unconfigured)
 * @return nullopt before configureLocalization succeeds
 */
std::optional<LocalizationConfig> getLocalizationConfigWithGeneration(std::uint32_t& generation);

/** The current configuration generation, without taking any lock. */
std::uint32_t localizationConfigGeneration();

/**
 * @brief Read every configured distance sensor
 *
 * Holds the service lock while it reads, and only while localization is
 * running. Once stopLocalization() returns, the library never touches the
 * sensors again, so they may be destroyed.
 *
 * @param readings replaced with one reading per configured sensor
 * @param generation set to the generation of the configuration the readings
 *        were taken with (see getLocalizationConfigWithGeneration)
 * @return false (and empty readings) if localization isn't running
 */
bool readLocalizationDistances(std::vector<DistanceReading>& readings, std::uint32_t& generation);

} // namespace odyssey

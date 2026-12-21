#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

// Internal to the dashboard. The auton selection saved on the micro SD card,
// kept hardware-free so the format and the restore rules are host-tested
// (tests/autonselector_tests.cpp).

namespace odyssey::selectionfile {

/**
 * The file contents for a selection: the name on the first line and the
 * index on the second. Line breaks inside the name become spaces.
 */
std::string format(const std::string& name, std::size_t index);

/**
 * @brief Decide which auton a saved file refers to
 *
 * The saved index wins when it is in range and the name there still matches,
 * so two autons sharing a name restore correctly. Otherwise (a stale index,
 * or an older file with the name alone) the first auton with the saved name
 * is used. An auton may have an empty name: that restores only when an index
 * line follows, so an empty file or a lone line break restores nothing.
 *
 * @param contents the file contents
 * @param names the name of each auton, in order
 * @return the index to select, or nullopt if the file is empty, garbled, or
 *         names no auton
 */
std::optional<std::size_t> resolve(const std::string& contents, const std::vector<std::string>& names);

} // namespace odyssey::selectionfile

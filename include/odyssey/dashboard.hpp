#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "odyssey/autonselector.hpp"

namespace odyssey {

/**
 * @brief Options for the brain-screen dashboard
 */
struct DashboardConfig {
        /** robot footprint drawn on the field map, inches */
        float robotWidth = 15;
        float robotLength = 15;
        /**
         * let the master controller's left/right arrows change the auton
         * while connected to a field or competition switch and disabled
         */
        bool controllerSelection = true;
        /** show the selected auton on the controller screen while it can be changed */
        bool controllerDisplay = true;
        /** save the selection to the micro SD card and restore it after a restart */
        bool rememberSelection = true;
        /** screen refresh period, ms. Touch and controller input are read every 20 ms */
        std::uint32_t refreshMs = 100;
};

/**
 * @brief Start the brain-screen dashboard and auton selector
 *
 * Draws the field with the robot and distance sensor rays, the pose, the
 * localization state with every distance sensor's reading, match state,
 * battery, and the auton selector. Tap the arrows on the screen to change
 * the auton (any time except during autonomous), or, while connected to a
 * field or competition switch and disabled, press left/right on the master
 * controller.
 *
 * Call it first thing in initialize(), before chassis.calibrate(), so the
 * screen comes up immediately. It runs on its own low-priority task and
 * picks up localization once it is configured. It owns the brain screen:
 * don't use LLEMU (pros::lcd) or LVGL alongside it.
 *
 * @param autons the routines to choose from, in display order
 * @param config optional settings
 * @return false (and no change) if the dashboard is already running
 */
bool startDashboard(std::vector<Auton> autons = {}, DashboardConfig config = {});

/**
 * @brief Run the selected auton on the calling task. Call from autonomous()
 *
 * @return false if the dashboard was never started, there are no autons, or
 *         the selected auton has no routine
 */
bool runSelectedAuton();

/** index of the selected auton (0 before startDashboard or with no autons) */
std::size_t getSelectedAuton();

/**
 * @brief Select an auton by index, as if picked on the screen
 *
 * @return false if the dashboard isn't running or the index is out of range
 */
bool selectAuton(std::size_t index);

/**
 * @brief Stop drawing and reading input, e.g. to use the screen yourself
 *
 * Waits until the dashboard has finished its frame and stopped, so nothing
 * of the dashboard's reaches the brain screen after it returns. If the auton
 * was being shown on the controller, the dashboard clears those lines first,
 * which can take about a quarter of a second (the controller drops writes
 * that come too close together); text you write to the controller afterwards
 * stays. The call holds no lock while it waits, so it is safe from a task
 * PROS may delete, and it gives up after half a second rather than hang.
 * Only a dashboard task starved that long (by a higher-priority task that
 * never delays) makes it give up, and then one more frame and the controller
 * clear may still land after it returns. The selection is kept. Does nothing before startDashboard(); repeating it
 * while paused returns at once.
 */
void pauseDashboard();

/** resume drawing and input after pauseDashboard() */
void resumeDashboard();

} // namespace odyssey

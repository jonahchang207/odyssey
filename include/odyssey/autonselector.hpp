#pragma once

#include <atomic>
#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace odyssey {

/**
 * @brief An autonomous routine the auton selector can run
 */
struct Auton {
        /** shown on the brain and controller screens */
        std::string name;
        /** the routine itself, called by runSelectedAuton() from autonomous() */
        std::function<void()> routine;
        /** optional one-line description shown under the name */
        std::string description = "";
};

/**
 * @brief A fixed list of autons with one of them selected
 *
 * The list is set at construction and never changes. The selection is
 * atomic, so one task (the dashboard) can change it while another
 * (autonomous) reads it. next() and previous() wrap around the ends.
 */
class AutonSelector {
    public:
        explicit AutonSelector(std::vector<Auton> autons = {});

        /** number of autons */
        std::size_t size() const;

        /** whether there are no autons */
        bool empty() const;

        /** the auton at an index, which must be less than size() */
        const Auton& at(std::size_t index) const;

        /** index of the selected auton (0 when empty) */
        std::size_t selectedIndex() const;

        /** the selected auton, or nullptr when there are none */
        const Auton* selected() const;

        /**
         * @brief Select an auton by index
         *
         * @return false (and no change) if the index is out of range
         */
        bool select(std::size_t index);

        /**
         * @brief Select the first auton with this name
         *
         * @return false (and no change) if no auton has the name
         */
        bool select(const std::string& name);

        /** select the next auton, wrapping from the last to the first */
        void next();

        /** select the previous auton, wrapping from the first to the last */
        void previous();

        /**
         * @brief Run the selected auton's routine on the calling task
         *
         * @return false if there are no autons or the routine is empty
         */
        bool run() const;

    private:
        const std::vector<Auton> autons;
        std::atomic<std::size_t> selection {0};
};

} // namespace odyssey

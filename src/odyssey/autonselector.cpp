#include <utility>

#include "odyssey/autonselector.hpp"

namespace odyssey {

AutonSelector::AutonSelector(std::vector<Auton> autons)
    : autons(std::move(autons)) {}

std::size_t AutonSelector::size() const { return autons.size(); }

bool AutonSelector::empty() const { return autons.empty(); }

const Auton& AutonSelector::at(std::size_t index) const { return autons.at(index); }

std::size_t AutonSelector::selectedIndex() const { return selection.load(); }

const Auton* AutonSelector::selected() const {
    if (autons.empty()) return nullptr;
    return &autons[selection.load()];
}

bool AutonSelector::select(std::size_t index) {
    if (index >= autons.size()) return false;
    selection.store(index);
    return true;
}

bool AutonSelector::select(const std::string& name) {
    for (std::size_t i = 0; i < autons.size(); i++) {
        if (autons[i].name == name) {
            selection.store(i);
            return true;
        }
    }
    return false;
}

void AutonSelector::next() {
    if (autons.empty()) return;
    std::size_t current = selection.load();
    while (!selection.compare_exchange_weak(current, (current + 1) % autons.size())) {}
}

void AutonSelector::previous() {
    if (autons.empty()) return;
    std::size_t current = selection.load();
    while (!selection.compare_exchange_weak(current,
                                            (current + autons.size() - 1) % autons.size())) {}
}

bool AutonSelector::run() const {
    const Auton* auton = selected();
    if (auton == nullptr || !auton->routine) return false;
    auton->routine();
    return true;
}

} // namespace odyssey

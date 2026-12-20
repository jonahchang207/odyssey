#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "odyssey/autonselector.hpp"

namespace {

int failures = 0;

void check(bool condition, const std::string &name) {
    if (!condition) {
        std::cerr << "FAIL: " << name << '\n';
        failures++;
    }
}

void testEmpty() {
    odyssey::AutonSelector selector;
    check(selector.empty() && selector.size() == 0, "default selector is empty");
    check(selector.selected() == nullptr, "nothing selected when empty");
    selector.next();
    selector.previous();
    check(selector.selectedIndex() == 0, "next/previous are no-ops when empty");
    check(!selector.select(0), "selecting into an empty list fails");
    check(!selector.run(), "running an empty selector reports failure");
}

void testSelection() {
    std::vector<std::string> ran;
    odyssey::AutonSelector selector({
        {"Left", [&] { ran.push_back("Left"); }, "four rings"},
        {"Right", [&] { ran.push_back("Right"); }},
        {"Skills", [&] { ran.push_back("Skills"); }},
    });
    check(selector.size() == 3, "size");
    check(selector.selectedIndex() == 0 && selector.selected()->name == "Left",
          "first auton selected by default");
    check(selector.at(0).description == "four rings" && selector.at(1).description.empty(),
          "descriptions are optional");

    selector.next();
    check(selector.selected()->name == "Right", "next");
    selector.next();
    selector.next();
    check(selector.selectedIndex() == 0, "next wraps from last to first");
    selector.previous();
    check(selector.selectedIndex() == 2, "previous wraps from first to last");

    check(selector.select(1) && selector.selectedIndex() == 1, "select by index");
    check(!selector.select(3) && selector.selectedIndex() == 1,
          "out-of-range index leaves the selection alone");
    check(selector.select(std::string("Skills")) && selector.selectedIndex() == 2,
          "select by name");
    check(!selector.select(std::string("Nope")) && selector.selectedIndex() == 2,
          "unknown name leaves the selection alone");

    check(selector.run() && ran.size() == 1 && ran[0] == "Skills", "run calls the selected routine");
}

void testEmptyRoutine() {
    odyssey::AutonSelector selector({{"Placeholder", nullptr}});
    check(!selector.run(), "an auton with no routine reports failure instead of crashing");
}

void testConcurrentStepping() {
    // two tasks stepping at once must never lose or corrupt a step
    odyssey::AutonSelector selector({{"A", nullptr}, {"B", nullptr}, {"C", nullptr}});
    std::thread forward([&] {
        for (int i = 0; i < 30000; i++) selector.next();
    });
    std::thread backward([&] {
        for (int i = 0; i < 30000; i++) selector.previous();
    });
    forward.join();
    backward.join();
    check(selector.selectedIndex() == 0, "equal steps each way return to the start");
}

} // namespace

int main() {
    testEmpty();
    testSelection();
    testEmptyRoutine();
    testConcurrentStepping();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All auton selector tests passed\n";
    return EXIT_SUCCESS;
}

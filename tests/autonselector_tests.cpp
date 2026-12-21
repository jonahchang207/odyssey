#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "odyssey/autonselector.hpp"
#include "selectionfile.hpp"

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

void testSelectionFile() {
    namespace file = odyssey::selectionfile;
    const std::vector<std::string> names = {"Rush", "Rush", "Skills", "Safe"};

    // the bug this format fixes: restoring by name alone cannot tell two
    // autons with one name apart
    odyssey::AutonSelector twins({{"Rush", nullptr, "red"}, {"Rush", nullptr, "blue"}});
    check(twins.select(std::string("Rush")) && twins.selectedIndex() == 0,
          "select(name) alone always lands on the first duplicate");

    check(file::format("Skills", 2) == "Skills\n2\n", "name on line 1, index on line 2");
    check(file::resolve(file::format("Rush", 1), names) == 1, "a duplicate name restores its own index");
    check(file::resolve(file::format("Rush", 0), names) == 0, "the first duplicate restores too");
    check(file::resolve(file::format("Safe", 3), names) == 3, "a unique name restores its index");

    // a stale or out-of-range index falls back to the first match by name
    check(file::resolve("Skills\n0\n", names) == 2, "index pointing at another name uses the name");
    check(file::resolve("Skills\n99\n", names) == 2, "out-of-range index uses the name");
    check(file::resolve("Rush\n3\n", names) == 0, "stale index for a duplicate name uses the first");
    check(file::resolve("Safe\n-1\n", names) == 3, "negative index uses the name");
    check(file::resolve("Safe\nabc\n", names) == 3, "non-numeric index uses the name");
    check(file::resolve("Safe\n99999999999999999999999999\n", names) == 3, "huge index uses the name");
    check(file::resolve("Safe\n\n", names) == 3, "empty index line uses the name");

    // files written before the index was added hold the name alone
    check(file::resolve("Skills\n", names) == 2, "legacy file with a trailing newline");
    check(file::resolve("Skills", names) == 2, "legacy file without a newline");
    check(file::resolve("Skills\r\n", names) == 2, "legacy file with CRLF");
    check(file::resolve("Rush\n", names) == 0, "legacy file with a duplicate name takes the first");
    check(file::resolve("Safe\r\n3\r\n", names) == 3, "CRLF line endings with an index");

    // nothing usable: no change
    check(!file::resolve("", names), "empty file");
    check(!file::resolve("\n", names), "blank line");
    check(!file::resolve("\n2\n", names), "index without a name");
    check(!file::resolve("Nope\n2\n", names), "unknown name");
    check(!file::resolve(std::string("\0\xff\xfe garbage", 12), names), "binary garbage");
    check(!file::resolve("Skills\n2\n", {}), "no autons");

    // an auton may have an empty name; its index line still identifies it
    const std::vector<std::string> blank = {"", "Skills", ""};
    check(file::resolve(file::format("", 0), blank) == 0, "an empty name restores its own index");
    check(file::resolve(file::format("", 2), blank) == 2, "a second empty name restores its own index");
    check(file::resolve("\n0\n", blank) == 0, "an empty first line with an index");
    check(file::resolve("\r\n2\r\n", blank) == 2, "an empty name with CRLF line endings");
    check(file::resolve("\n1\n", blank) == 0, "an index at a named auton falls back to the first empty name");
    check(file::resolve("\n99\n", blank) == 0, "an out-of-range index falls back to the first empty name");
    check(!file::resolve("\n1\n", {"Rush", "Skills"}), "an empty name with no empty-named auton restores nothing");
    check(!file::resolve("\n", blank), "a lone line break restores nothing, even with an empty-named auton");
    check(!file::resolve("\n\n", blank), "an empty index line restores nothing");
    check(!file::resolve("\nabc\n", blank), "an unreadable index restores nothing for an empty name");
    check(!file::resolve("", blank), "an empty file restores nothing, even with an empty-named auton");

    // spaces, long names, and names that cannot be written on one line
    const std::vector<std::string> odd = {
        "Right Side Rush", std::string(300, 'a') + "1", std::string(300, 'a') + "2", "two\nlines", " padded "};
    check(file::resolve(file::format(odd[0], 0), odd) == 0, "names with spaces round-trip");
    check(file::resolve(file::format(odd[1], 1), odd) == 1, "a 300-character name round-trips");
    check(file::resolve(file::format(odd[2], 2), odd) == 2, "long names differing only at the end stay distinct");
    check(file::resolve("Right\n0\n", odd) == std::nullopt, "a prefix of a name is not the name");
    check(file::resolve(file::format(odd[3], 3), odd) == 3, "a name with a line break round-trips");
    check(file::resolve(file::format(odd[4], 4), odd) == 4, "leading and trailing spaces are part of the name");
}

} // namespace

int main() {
    testEmpty();
    testSelection();
    testEmptyRoutine();
    testConcurrentStepping();
    testSelectionFile();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All auton selector tests passed\n";
    return EXIT_SUCCESS;
}

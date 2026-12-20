#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "../src/odyssey/dashboardview.hpp"
#include "../src/odyssey/framebuffer.hpp"

namespace {

using namespace odyssey::dashboard;

int failures = 0;

void check(bool condition, const std::string &name) {
    if (!condition) {
        std::cerr << "FAIL: " << name << '\n';
        failures++;
    }
}

int countColor(const Framebuffer &buffer, std::uint32_t color) {
    int count = 0;
    for (int y = 0; y < buffer.height(); y++)
        for (int x = 0; x < buffer.width(); x++)
            count += buffer.pixel(x, y) == color;
    return count;
}

void testRectanglesAndClipping() {
    Framebuffer buffer(20, 10);
    buffer.clear(0x000000);
    buffer.fillRect(-5, -5, 8, 8, 0xFFFFFF); // hangs off the top-left corner
    check(countColor(buffer, 0xFFFFFF) == 9, "fill is clipped to the buffer");
    check(buffer.pixel(2, 2) == 0xFFFFFF && buffer.pixel(3, 3) == 0, "fill covers exactly its area");

    buffer.clear(0);
    buffer.setClip(5, 2, 9, 4);
    buffer.fillRect(0, 0, 20, 10, 0x00FF00);
    check(countColor(buffer, 0x00FF00) == 15, "fill respects the clip rectangle (inclusive)");
    buffer.resetClip();
    buffer.fillRect(18, 8, 10, 10, 0x0000FF);
    check(countColor(buffer, 0x0000FF) == 4, "reset clip restores the full buffer");

    buffer.clear(0);
    buffer.drawRect(2, 2, 5, 4, 0xFFFFFF);
    check(countColor(buffer, 0xFFFFFF) == 14, "outline has 2w + 2h - 4 pixels");
    check(buffer.pixel(4, 3) == 0, "outline leaves the inside empty");
    check(buffer.pixel(-1, 0) == 0 && buffer.pixel(0, 99) == 0, "reads outside the buffer are 0");
}

void testLines() {
    Framebuffer buffer(30, 30);
    buffer.clear(0);
    buffer.drawLine(2, 3, 20, 11, 0xFFFFFF);
    check(buffer.pixel(2, 3) == 0xFFFFFF && buffer.pixel(20, 11) == 0xFFFFFF,
          "line includes both endpoints");
    check(countColor(buffer, 0xFFFFFF) == 19, "line steps one pixel per major-axis unit");
    buffer.clear(0);
    buffer.drawLine(20, 11, 2, 3, 0xFFFFFF);
    check(countColor(buffer, 0xFFFFFF) == 19, "line draws the same either direction");
    buffer.clear(0);
    buffer.drawLine(-100, 15, 100, 15, 0xFFFFFF);
    check(countColor(buffer, 0xFFFFFF) == 30, "off-screen line is clipped, not wrapped");
}

void testCircleAndPolygon() {
    Framebuffer buffer(40, 40);
    buffer.clear(0);
    buffer.fillCircle(20, 20, 5, 0xFFFFFF);
    const int area = countColor(buffer, 0xFFFFFF);
    check(area > 70 && area < 100, "circle area is about pi r^2 (" + std::to_string(area) + ")");
    check(buffer.pixel(20, 20) == 0xFFFFFF && buffer.pixel(26, 20) == 0, "circle center and edge");

    buffer.clear(0);
    buffer.fillConvexPolygon({{10, 10}, {20, 10}, {20, 20}, {10, 20}}, 0xFFFFFF);
    check(countColor(buffer, 0xFFFFFF) == 100, "axis-aligned square covers exactly its pixels");
    buffer.clear(0);
    buffer.fillConvexPolygon({{20, 5}, {35, 30}, {5, 30}}, 0xFFFFFF);
    const int triangle = countColor(buffer, 0xFFFFFF);
    check(triangle > 360 && triangle < 390,
          "triangle area matches its geometry (" + std::to_string(triangle) + ")");
    check(buffer.pixel(20, 20) == 0xFFFFFF && buffer.pixel(8, 10) == 0, "triangle inside/outside");
}

void testText() {
    Framebuffer buffer(120, 40);
    buffer.clear(0);
    check(Framebuffer::textWidth(kFontLarge, "12.5") == 40, "text width is chars x cell width");
    const int drawn = buffer.drawText(3, 4, kFontSmall, 0xFFFFFF, "Hi");
    check(drawn == 12, "drawText reports its width");
    int minX = 1000;
    int maxX = -1;
    int minY = 1000;
    int maxY = -1;
    for (int y = 0; y < buffer.height(); y++)
        for (int x = 0; x < buffer.width(); x++)
            if (buffer.pixel(x, y)) {
                minX = std::min(minX, x);
                maxX = std::max(maxX, x);
                minY = std::min(minY, y);
                maxY = std::max(maxY, y);
            }
    check(minX >= 3 && maxX < 15 && minY >= 4 && maxY < 17, "glyphs stay inside their cells");

    buffer.clear(0);
    buffer.drawText(0, 0, kFontSmall, 0xFFFFFF, " ");
    check(countColor(buffer, 0xFFFFFF) == 0, "space is blank");
    Framebuffer question(20, 20);
    question.clear(0);
    question.drawText(0, 0, kFontSmall, 0xFFFFFF, "?");
    Framebuffer unknown(20, 20);
    unknown.clear(0);
    unknown.drawText(0, 0, kFontSmall, 0xFFFFFF, "\x01");
    bool same = true;
    for (int y = 0; y < 20; y++)
        for (int x = 0; x < 20; x++)
            same = same && question.pixel(x, y) == unknown.pixel(x, y);
    check(same, "non-printable characters draw as '?'");
}

constexpr std::uint32_t kAccent = 0x00BCD4;

/** accent pixels left/right/above/below the field center, within the robot's reach */
struct Spread {
    int left = 0;
    int right = 0;
    int up = 0;
    int down = 0;
};

Spread accentAroundCenter(const Framebuffer &buffer) {
    // the default field maps (0, 0) to pixel (119.5, 119.5)
    Spread spread;
    for (int y = 100; y < 140; y++)
        for (int x = 100; x < 140; x++) {
            if (buffer.pixel(x, y) != kAccent) continue;
            spread.left += x < 116;
            spread.right += x > 123;
            spread.up += y < 116;
            spread.down += y > 123;
        }
    return spread;
}

void testHitTargets() {
    const View view;
    check(view.hitTest(250, 200) == TouchTarget::Previous, "left auton button");
    check(view.hitTest(465, 230) == TouchTarget::Next, "right auton button");
    check(view.hitTest(358, 205) == TouchTarget::None, "auton name is not a button");
    check(view.hitTest(250, 100) == TouchTarget::None, "telemetry is not a button");
    check(view.hitTest(60, 200) == TouchTarget::None, "field is not a button");
}

void testRobotHeading() {
    const View view;
    Framebuffer buffer(kScreenWidth, kScreenHeight);
    Snapshot snapshot;

    snapshot.heading = 0; // facing +y: up on screen
    view.render(buffer, snapshot);
    Spread spread = accentAroundCenter(buffer);
    check(spread.up > 10 && spread.down == 0, "heading 0 faces up the screen");

    snapshot.heading = 90; // compass 90 = +x: right on screen
    view.render(buffer, snapshot);
    spread = accentAroundCenter(buffer);
    check(spread.right > 10 && spread.left == 0, "heading 90 faces right");

    snapshot.heading = -90; // same as 270: left
    view.render(buffer, snapshot);
    spread = accentAroundCenter(buffer);
    check(spread.left > 10 && spread.right == 0, "heading -90 faces left");

    snapshot.heading = 0;
    snapshot.x = 35.1f; // one and a half tiles right of center
    view.render(buffer, snapshot);
    check(accentAroundCenter(buffer).up == 0, "moving the robot moves its drawing");
    check(buffer.pixel(119 + 56, 119 + 4) == 0x121212, "robot drawn at its field position");
}

void testOffField() {
    const View view;
    Framebuffer buffer(kScreenWidth, kScreenHeight);
    Snapshot snapshot;
    snapshot.x = 500; // far right of the map
    view.render(buffer, snapshot);
    int marker = 0;
    for (int y = 110; y < 130; y++)
        for (int x = 220; x < 232; x++) marker += buffer.pixel(x, y) == kAccent;
    check(marker > 0, "an off-map robot is marked at the nearest edge");
}

void testHostileInputs() {
    // non-finite and absurd values must neither crash nor hang the screen task
    const View view;
    Framebuffer buffer(kScreenWidth, kScreenHeight);
    Snapshot snapshot;
    snapshot.x = std::numeric_limits<float>::quiet_NaN();
    snapshot.heading = std::numeric_limits<float>::infinity();
    snapshot.localizationConfigured = true;
    SensorReadout wild;
    wild.label = "WILD";
    wild.hasRay = true;
    wild.originX = 1e30f;
    wild.endX = -1e30f;
    wild.endY = std::numeric_limits<float>::quiet_NaN();
    wild.rangeInches = std::numeric_limits<float>::quiet_NaN();
    snapshot.sensors = {wild, wild};
    snapshot.field = {{0, 0, 0, 0}}; // degenerate map
    snapshot.batteryPercent = 250;
    snapshot.autonCount = 1;
    snapshot.autonName = std::string(200, 'A');
    view.render(buffer, snapshot);
    check(true, "hostile snapshot renders");

    snapshot.x = 1e30f;
    snapshot.y = -1e30f;
    snapshot.heading = 45;
    view.render(buffer, snapshot);
    check(true, "astronomical pose renders");
}

void testFormatting() {
    check(fitText("Skills", kFontSmall, 60) == "Skills", "short text is untouched");
    const std::string fitted = fitText("Elimination Left Side", kFontSmall, 60);
    check(fitted == "Eliminat.." && Framebuffer::textWidth(kFontSmall, fitted) <= 60,
          "long text is cut with .. to fit (" + fitted + ")");
    check(fitText("abcdef", kFontSmall, 12) == "ab", "too narrow for dots keeps what fits");

    check(formatTenths(12.34f) == "12.3", "tenths");
    check(formatTenths(-0.04f) == "0.0", "no negative zero");
    check(formatTenths(-7.86f) == "-7.9", "negative values round to nearest");
    check(formatTenths(std::numeric_limits<float>::quiet_NaN()) == "--", "NaN shows as --");

    check(wrapHeading(-90) == 270, "negative headings wrap");
    check(wrapHeading(359.96f) == 0, "rounding up to 360 wraps to 0");
    check(wrapHeading(720.4f) > 0.39f && wrapHeading(720.4f) < 0.41f, "multiple turns wrap");
}

void testBattery() {
    const View view;
    Framebuffer buffer(kScreenWidth, kScreenHeight);
    Snapshot snapshot;
    const auto gaugeFill = [&] {
        int lit = 0;
        for (int x = 400; x < 450; x++) lit += buffer.pixel(x, 12) != 0;
        return lit;
    };
    snapshot.batteryPercent = 100;
    view.render(buffer, snapshot);
    const int full = gaugeFill();
    snapshot.batteryPercent = 50;
    view.render(buffer, snapshot);
    const int half = gaugeFill();
    snapshot.batteryPercent = -1;
    view.render(buffer, snapshot);
    const int unknown = gaugeFill();
    check(full > half && half > unknown, "battery gauge fills with charge and is empty when unknown");
    check(buffer.pixel(469, 12) != 0xFF5252, "unknown battery is not shown as a low-battery warning");
}

void testCustomField() {
    // a 72 x 144 in half field: the map scales to its longer side
    const View view;
    Framebuffer buffer(kScreenWidth, kScreenHeight);
    Snapshot snapshot;
    snapshot.field = odyssey::mcl::FieldModel::rectangle(0, 72, -72, 72).segments;
    snapshot.x = 36;
    view.render(buffer, snapshot);
    // (row 130 is between tile lines)
    check(buffer.pixel(64, 130) != 0, "half field is centered with its left wall a quarter in");
    bool outsideEmpty = true;
    for (int x = 8; x < 62; x++) outsideEmpty = outsideEmpty && buffer.pixel(x, 130) == 0;
    check(outsideEmpty, "no tiles are drawn outside the walls");
}

} // namespace

int main() {
    testRectanglesAndClipping();
    testLines();
    testCircleAndPolygon();
    testText();
    testHitTargets();
    testRobotHeading();
    testOffField();
    testHostileInputs();
    testFormatting();
    testBattery();
    testCustomField();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All dashboard tests passed\n";
    return EXIT_SUCCESS;
}

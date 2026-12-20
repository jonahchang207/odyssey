#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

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

} // namespace

int main() {
    testRectanglesAndClipping();
    testLines();
    testCircleAndPolygon();
    testText();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All dashboard tests passed\n";
    return EXIT_SUCCESS;
}

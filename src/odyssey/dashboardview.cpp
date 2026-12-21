#include <algorithm>
#include <cmath>
#include <cstdio>

#include "dashboardview.hpp"

namespace odyssey::dashboard {
namespace {

// palette: black, white and grays, with one accent for live state
constexpr std::uint32_t kBlack = 0x000000;
constexpr std::uint32_t kWhite = 0xFFFFFF;
constexpr std::uint32_t kMuted = 0x8C8C8C; // secondary text
constexpr std::uint32_t kDim = 0x505050;   // inactive text and marks
constexpr std::uint32_t kRule = 0x2E2E2E;  // dividers and button outlines
constexpr std::uint32_t kGrid = 0x262626;  // field tiles
constexpr std::uint32_t kWall = 0xB4B4B4;
constexpr std::uint32_t kRobotFill = 0x121212;
constexpr std::uint32_t kAccent = 0x00BCD4;
constexpr std::uint32_t kWarning = 0xFF5252;

// layout, in pixels. Left: a square field. Right: a 228 px panel
constexpr int kFieldX = 8;
constexpr int kFieldY = 8;
constexpr int kFieldSize = 224;
constexpr int kPanelX = 244;
constexpr int kPanelRight = 471; // inclusive
constexpr int kPanelWidth = kPanelRight - kPanelX + 1;
constexpr int kColumn = 76;
constexpr int kAutonDivider = 172;
constexpr int kAutonTop = 176;
constexpr int kAutonHeight = 58;
constexpr int kButtonWidth = 40;
constexpr int kSensorTop = 94;
constexpr int kSensorPitch = 15;
constexpr std::size_t kSensorRows = 4;

constexpr float kDefaultHalfField = 70.2f;
constexpr float kPixelLimit = 4096.0f;

/**
 * Clamp a screen coordinate far enough off screen to clip normally but close
 * enough that lround stays defined and line loops stay short. NaN maps off
 * screen too (std::clamp would pass it through).
 */
float clampPixel(float value) {
    if (std::isnan(value)) return -kPixelLimit;
    return std::clamp(value, -kPixelLimit, kPixelLimit);
}

int pixel(float value) { return static_cast<int>(std::lround(clampPixel(value))); }

bool finite(float a, float b) { return std::isfinite(a) && std::isfinite(b); }

/** Maps field inches onto the field square, +y up. */
struct FieldMap {
        float left;  // field x at the square's left edge
        float top;   // field y at the square's top edge
        float span;  // inches across the square
        float scale; // pixels per inch
        float minX;  // wall bounds, inches
        float maxX;
        float minY;
        float maxY;

        int px(float x) const { return pixel(kFieldX + (x - left) * scale); }
        int py(float y) const { return pixel(kFieldY + (top - y) * scale); }
};

std::vector<mcl::Segment> wallsOf(const Snapshot& snapshot) {
    if (!snapshot.field.empty()) return snapshot.field;
    return mcl::FieldModel::rectangle(-kDefaultHalfField, kDefaultHalfField, -kDefaultHalfField,
                                      kDefaultHalfField)
        .segments;
}

FieldMap mapFor(const std::vector<mcl::Segment>& walls) {
    float minX = walls[0].x1;
    float maxX = minX;
    float minY = walls[0].y1;
    float maxY = minY;
    for (const mcl::Segment& wall : walls) {
        minX = std::min({minX, wall.x1, wall.x2});
        maxX = std::max({maxX, wall.x1, wall.x2});
        minY = std::min({minY, wall.y1, wall.y2});
        maxY = std::max({maxY, wall.y1, wall.y2});
    }
    float span = std::max(maxX - minX, maxY - minY);
    if (!(span > 0) || !std::isfinite(span)) span = 2 * kDefaultHalfField;
    float centerX = (minX + maxX) / 2;
    float centerY = (minY + maxY) / 2;
    if (!finite(centerX, centerY)) centerX = centerY = 0;
    if (!finite(minX, maxX) || !finite(minY, maxY)) {
        minX = minY = -kDefaultHalfField;
        maxX = maxY = kDefaultHalfField;
    }
    return {centerX - span / 2, centerY + span / 2, span, (kFieldSize - 1) / span,
            minX, maxX, minY, maxY};
}

void rule(Framebuffer& buffer, int y) { buffer.fillRect(kPanelX, y, kPanelWidth, 1, kRule); }

void centeredText(Framebuffer& buffer, int left, int width, int y, const Font& font,
                  std::uint32_t color, const std::string& text) {
    const std::string fitted = fitText(text, font, width);
    buffer.drawText(left + (width - Framebuffer::textWidth(font, fitted)) / 2, y, font, color,
                    fitted);
}

void rightText(Framebuffer& buffer, int right, int y, const Font& font, std::uint32_t color,
               const std::string& text) {
    buffer.drawText(right - Framebuffer::textWidth(font, text) + 1, y, font, color, text);
}

/** a two-pixel chevron centered at (x, y), pointing left or right */
void chevron(Framebuffer& buffer, int x, int y, bool left, std::uint32_t color) {
    const int tip = left ? -4 : 4;
    for (int offset = 0; offset < 2; offset++) {
        const int shift = left ? offset : -offset;
        buffer.drawLine(x - tip + shift, y - 8, x + tip + shift, y, color);
        buffer.drawLine(x + tip + shift, y, x - tip + shift, y + 8, color);
    }
}

} // namespace

std::string fitText(const std::string& text, const Font& font, int maxWidth) {
    if (Framebuffer::textWidth(font, text) <= maxWidth) return text;
    const int characters = std::max(0, maxWidth / font.width);
    if (characters <= 2) return text.substr(0, characters);
    return text.substr(0, characters - 2) + "..";
}

std::string formatTenths(float value) {
    if (!std::isfinite(value)) return "--";
    double rounded = std::round(static_cast<double>(value) * 10.0) / 10.0;
    if (rounded == 0) rounded = 0; // turns -0.0 into 0.0
    char text[32];
    std::snprintf(text, sizeof(text), "%.1f", rounded);
    return text;
}

float wrapHeading(float degrees) {
    if (!std::isfinite(degrees)) return degrees;
    const double rounded = std::round(static_cast<double>(degrees) * 10.0) / 10.0;
    double wrapped = std::fmod(rounded, 360.0);
    if (wrapped < 0) wrapped += 360.0;
    if (wrapped >= 360.0) wrapped -= 360.0;
    return static_cast<float>(wrapped);
}

View::View(ViewConfig config)
    : config_(config) {}

void View::render(Framebuffer& buffer, const Snapshot& snapshot) const {
    buffer.resetClip();
    buffer.clear(kBlack);
    drawField(buffer, snapshot);
    drawHeader(buffer, snapshot);
    drawPose(buffer, snapshot);
    drawLocalization(buffer, snapshot);
    drawAutons(buffer, snapshot);
}

TouchTarget View::hitTest(int x, int y) const {
    // generous targets: the whole outer third of the auton strip on each side
    if (y < kAutonDivider) return TouchTarget::None;
    if (x >= kPanelX - 4 && x < kPanelX + 64) return TouchTarget::Previous;
    if (x > kPanelRight - 64) return TouchTarget::Next;
    return TouchTarget::None;
}

void View::drawField(Framebuffer& buffer, const Snapshot& snapshot) const {
    const std::vector<mcl::Segment> walls = wallsOf(snapshot);
    const FieldMap map = mapFor(walls);
    buffer.setClip(kFieldX, kFieldY, kFieldX + kFieldSize - 1, kFieldY + kFieldSize - 1);

    // tiles: the longer side holds six, laid out from the walls inward
    const float tile = map.span / 6;
    const int wallLeft = map.px(map.minX);
    const int wallRight = map.px(map.maxX);
    const int wallTop = map.py(map.maxY);
    const int wallBottom = map.py(map.minY);
    for (int k = 1; k < 6 && map.minX + k * tile < map.maxX - 0.5f; k++)
        buffer.fillRect(map.px(map.minX + k * tile), wallTop, 1, wallBottom - wallTop + 1, kGrid);
    for (int k = 1; k < 6 && map.minY + k * tile < map.maxY - 0.5f; k++)
        buffer.fillRect(wallLeft, map.py(map.minY + k * tile), wallRight - wallLeft + 1, 1, kGrid);
    for (const mcl::Segment& wall : walls)
        buffer.drawLine(map.px(wall.x1), map.py(wall.y1), map.px(wall.x2), map.py(wall.y2), kWall);

    // distance sensor rays, under the robot
    for (const SensorReadout& sensor : snapshot.sensors) {
        if (!sensor.hasRay || !finite(sensor.originX, sensor.originY) ||
            !finite(sensor.endX, sensor.endY))
            continue;
        const bool rejected = sensor.health == SensorHealth::Rejected;
        const int endX = map.px(sensor.endX);
        const int endY = map.py(sensor.endY);
        buffer.drawLine(map.px(sensor.originX), map.py(sensor.originY), endX, endY,
                        rejected ? kDim : kMuted);
        buffer.fillCircle(endX, endY, rejected ? 1 : 2, rejected ? kMuted : kWhite);
    }
    if (!finite(snapshot.x, snapshot.y) || !std::isfinite(snapshot.heading)) {
        buffer.resetClip();
        return;
    }

    // the robot: a filled footprint, white outline, accent front edge
    const float theta = (90.0f - snapshot.heading) * 3.14159265f / 180.0f;
    const float forwardX = std::cos(theta);
    const float forwardY = std::sin(theta);
    const float rightX = std::sin(theta);
    const float rightY = -std::cos(theta);
    // polygon space puts pixel i's center at i + 0.5, so it lines up with the
    // rounded pixel indexes FieldMap gives lines
    const auto corner = [&](float right, float forward) {
        return Point {clampPixel(kFieldX + 0.5f +
                                 (snapshot.x + forward * forwardX + right * rightX - map.left) * map.scale),
                      clampPixel(kFieldY + 0.5f +
                                 (map.top - (snapshot.y + forward * forwardY + right * rightY)) * map.scale)};
    };
    const float halfWidth = config_.robotWidth / 2;
    const float halfLength = config_.robotLength / 2;
    const std::vector<Point> body {corner(-halfWidth, halfLength), corner(halfWidth, halfLength),
                                   corner(halfWidth, -halfLength), corner(-halfWidth, -halfLength)};
    buffer.fillConvexPolygon(body, kRobotFill);
    const auto line = [&](const Point& a, const Point& b, std::uint32_t color) {
        buffer.drawLine(static_cast<int>(std::lround(a.x - 0.5f)), static_cast<int>(std::lround(a.y - 0.5f)),
                        static_cast<int>(std::lround(b.x - 0.5f)), static_cast<int>(std::lround(b.y - 0.5f)),
                        color);
    };
    line(body[1], body[2], kWhite);
    line(body[2], body[3], kWhite);
    line(body[3], body[0], kWhite);
    line(body[0], body[1], kAccent);
    const Point center = corner(0, 0);
    const Point nose = corner(0, halfLength);
    line(center, nose, kAccent);

    // off the map (e.g. poses not in field coordinates): mark the nearest edge
    const float minimum = kFieldX + 3.0f;
    const float maximum = kFieldX + kFieldSize - 4.0f;
    if (center.x < kFieldX || center.y < kFieldY || center.x >= kFieldX + kFieldSize ||
        center.y >= kFieldY + kFieldSize) {
        buffer.fillCircle(static_cast<int>(std::clamp(center.x, minimum, maximum)),
                          static_cast<int>(std::clamp(center.y, minimum, maximum)), 3, kAccent);
    }

    buffer.resetClip();
}

void View::drawHeader(Framebuffer& buffer, const Snapshot& snapshot) const {
    const int y = 6;
    const int stateWidth = buffer.drawText(kPanelX, y, kFontSmallBold, kWhite, snapshot.matchState);
    if (!snapshot.connection.empty())
        buffer.drawText(kPanelX + stateWidth + 8, y, kFontSmall, kMuted, snapshot.connection);

    // battery: percentage at the right edge, a small gauge before it.
    // Negative means the reading failed
    const bool known = snapshot.batteryPercent >= 0;
    const int percent = std::clamp(snapshot.batteryPercent, 0, 100);
    const std::string label = known ? std::to_string(percent) + "%" : "--";
    const std::uint32_t color = !known ? kMuted : percent < 25 ? kWarning : kWhite;
    rightText(buffer, kPanelRight, y, kFontSmall, color, label);
    const int gaugeRight = kPanelRight - Framebuffer::textWidth(kFontSmall, label) - 6;
    const int gaugeX = gaugeRight - 21;
    buffer.drawRect(gaugeX, y + 2, 20, 10, kMuted);
    buffer.fillRect(gaugeX + 20, y + 5, 2, 4, kMuted);
    buffer.fillRect(gaugeX + 2, y + 4, (16 * percent + 50) / 100, 6, color);
    rule(buffer, 24);
}

void View::drawPose(Framebuffer& buffer, const Snapshot& snapshot) const {
    const char* labels[] = {"X  IN", "Y  IN", "HEADING"};
    const std::string values[] = {formatTenths(snapshot.x), formatTenths(snapshot.y),
                                  formatTenths(wrapHeading(snapshot.heading))};
    for (int column = 0; column < 3; column++) {
        const int x = kPanelX + column * kColumn;
        buffer.drawText(x, 30, kFontSmall, kMuted, labels[column]);
        buffer.drawText(x, 44, kFontLarge, kWhite, fitText(values[column], kFontLarge, kColumn - 4));
    }
    rule(buffer, 70);
}

void View::drawLocalization(Framebuffer& buffer, const Snapshot& snapshot) const {
    const int y = 76;
    if (!snapshot.localizationConfigured) {
        buffer.drawText(kPanelX, y, kFontSmallBold, kMuted, "LOCALIZATION OFF");
        buffer.drawText(kPanelX, y + 20, kFontSmall, kDim, "configureLocalization() shows");
        buffer.drawText(kPanelX, y + 35, kFontSmall, kDim, "distance sensors here");
        rule(buffer, kAutonDivider);
        return;
    }

    const int estimatorWidth = buffer.drawText(kPanelX, y, kFontSmallBold, kWhite, snapshot.estimator);
    buffer.drawText(kPanelX + estimatorWidth + 8, y, kFontSmall, kMuted, snapshot.mode);
    rightText(buffer, kPanelRight, y, kFontSmall, snapshot.tracking ? kWhite : kMuted, snapshot.state);
    const int dotX = kPanelRight - Framebuffer::textWidth(kFontSmall, snapshot.state) - 7;
    buffer.fillCircle(dotX, y + 7, 3, snapshot.tracking ? kAccent : kDim);

    const std::size_t shown = std::min(snapshot.sensors.size(), kSensorRows);
    for (std::size_t i = 0; i < shown; i++) {
        const int rowY = kSensorTop + static_cast<int>(i) * kSensorPitch;
        const bool overflow = i + 1 == kSensorRows && snapshot.sensors.size() > kSensorRows;
        if (overflow) {
            buffer.drawText(kPanelX, rowY, kFontSmall, kDim,
                            "+" + std::to_string(snapshot.sensors.size() - kSensorRows + 1) + " MORE");
            break;
        }
        const SensorReadout& sensor = snapshot.sensors[i];
        buffer.drawText(kPanelX, rowY, kFontSmall, kMuted, fitText(sensor.label, kFontSmall, 60));

        std::string range = "--";
        std::string verdict;
        std::uint32_t rangeColor = kWhite;
        std::uint32_t verdictColor = kMuted;
        switch (sensor.health) {
            case SensorHealth::Accepted:
                range = formatTenths(sensor.rangeInches) + " in";
                verdict = "OK";
                verdictColor = kAccent;
                break;
            case SensorHealth::Rejected:
                range = formatTenths(sensor.rangeInches) + " in";
                rangeColor = kMuted;
                verdict = sensor.verdict;
                break;
            case SensorHealth::Raw: range = formatTenths(sensor.rangeInches) + " in"; break;
            case SensorHealth::NoObject:
                rangeColor = kDim;
                verdict = "NO OBJECT";
                verdictColor = kDim;
                break;
            case SensorHealth::Offline:
                rangeColor = kWarning;
                verdict = "OFFLINE";
                verdictColor = kWarning;
                break;
            case SensorHealth::Idle: rangeColor = kDim; break;
        }
        rightText(buffer, kPanelX + 125, rowY, kFontSmall, rangeColor, range);
        buffer.drawText(kPanelX + 138, rowY, kFontSmall, verdictColor, fitText(verdict, kFontSmall, 90));
    }

    std::string stats;
    if (snapshot.positionSigma >= 0) stats += "SIGMA " + formatTenths(snapshot.positionSigma) + " in";
    if (snapshot.odometryOffset >= 0) {
        if (!stats.empty()) stats += "   ";
        stats += "ODOM DIFF " + formatTenths(snapshot.odometryOffset) + " in";
    }
    buffer.drawText(kPanelX, kSensorTop + static_cast<int>(kSensorRows) * kSensorPitch + 2, kFontSmall,
                    kDim, fitText(stats, kFontSmall, kPanelWidth));
    rule(buffer, kAutonDivider);
}

void View::drawAutons(Framebuffer& buffer, const Snapshot& snapshot) const {
    const bool canStep = !snapshot.autonLocked && snapshot.autonCount > 1;
    const std::uint32_t outline = snapshot.controllerSelecting && canStep ? kAccent : kRule;
    const std::uint32_t arrow = canStep ? kWhite : kDim;
    const int nextX = kPanelRight - kButtonWidth + 1;
    buffer.drawRect(kPanelX, kAutonTop, kButtonWidth, kAutonHeight, outline);
    buffer.drawRect(nextX, kAutonTop, kButtonWidth, kAutonHeight, outline);
    chevron(buffer, kPanelX + kButtonWidth / 2, kAutonTop + kAutonHeight / 2, true, arrow);
    chevron(buffer, nextX + kButtonWidth / 2, kAutonTop + kAutonHeight / 2, false, arrow);

    const int left = kPanelX + kButtonWidth + 4;
    const int width = nextX - 4 - left;
    if (snapshot.autonCount == 0) {
        centeredText(buffer, left, width, kAutonTop + 4, kFontSmall, kMuted, "AUTON");
        centeredText(buffer, left, width, kAutonTop + 20, kFontMediumBold, kDim, "NONE");
        centeredText(buffer, left, width, kAutonTop + 40, kFontSmall, kDim, "pass autons to start");
        return;
    }
    const std::string position = snapshot.autonLocked
                                     ? "RUNNING"
                                     : "AUTON " + std::to_string(snapshot.autonIndex + 1) + " OF " +
                                           std::to_string(snapshot.autonCount);
    centeredText(buffer, left, width, kAutonTop + 4, kFontSmall,
                 snapshot.controllerSelecting && canStep ? kAccent : kMuted, position);
    centeredText(buffer, left, width, kAutonTop + 20, kFontMediumBold, kWhite, snapshot.autonName);
    centeredText(buffer, left, width, kAutonTop + 40, kFontSmall, kMuted, snapshot.autonDescription);
}

void chooseSensorReading(SensorReadout& readout, const SensorEvidence& evidence) {
    const bool judged = evidence.judged.has_value();
    const std::optional<SensorSample>& sample = judged ? evidence.judged : evidence.live;
    if (!sample) {
        readout.health = SensorHealth::Idle; // not read, so nothing to report
        return;
    }
    switch (sample->kind) {
        case SensorSample::Kind::Offline: readout.health = SensorHealth::Offline; break;
        case SensorSample::Kind::NoObject: readout.health = SensorHealth::NoObject; break;
        case SensorSample::Kind::Distance:
            readout.rangeInches = sample->inches;
            readout.health = SensorHealth::Raw;
            if (judged) {
                readout.health = evidence.accepted ? SensorHealth::Accepted : SensorHealth::Rejected;
                readout.verdict = evidence.verdict;
            }
            break;
    }
}

std::string directionLabel(float yaw) {
    // wrap to (-180, 180]
    float wrapped = std::fmod(yaw, 360.0f);
    if (wrapped <= -180.0f) wrapped += 360.0f;
    else if (wrapped > 180.0f) wrapped -= 360.0f;
    if (std::fabs(wrapped) < 45.0f) return "FRONT";
    if (wrapped >= 45.0f && wrapped < 135.0f) return "RIGHT";
    if (wrapped <= -45.0f && wrapped > -135.0f) return "LEFT";
    return "BACK";
}

} // namespace odyssey::dashboard

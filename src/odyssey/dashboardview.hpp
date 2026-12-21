#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "framebuffer.hpp"
#include "odyssey/mcl.hpp"

// Internal to the dashboard: lays out and draws one frame from a snapshot of
// robot state. Hardware-free; dashboard.cpp gathers the snapshot on the
// brain, and tests/dashboard_tests.cpp and tools/dashboard_preview.cpp render
// it on a computer.

namespace odyssey::dashboard {

constexpr int kScreenWidth = 480;
constexpr int kScreenHeight = 240;

enum class SensorHealth {
    /** the localization filter used this reading */
    Accepted,
    /** the filter rejected it (verdict says why) */
    Rejected,
    /** a reading the filter has not judged (localization off or no telemetry) */
    Raw,
    /** the sensor sees nothing in range */
    NoObject,
    /** the sensor can't be read */
    Offline,
    /** localization isn't running, so the sensor isn't being read (shown as "--") */
    Idle
};

struct SensorReadout {
        std::string label;
        /** inches; only meaningful for Accepted, Rejected and Raw */
        float rangeInches = 0;
        SensorHealth health = SensorHealth::Raw;
        /** short reason for Rejected, e.g. "GATED" */
        std::string verdict;
        /** field-frame ray from the sensor to where it is reading */
        bool hasRay = false;
        float originX = 0;
        float originY = 0;
        float endX = 0;
        float endY = 0;
};

/** one distance sensor reading, interpreted */
struct SensorSample {
        enum class Kind { Offline, NoObject, Distance };
        Kind kind = Kind::Offline;
        /** only meaningful for Distance */
        float inches = 0;
};

/** What the dashboard knows about one sensor this frame. */
struct SensorEvidence {
        /** the exact reading the localization filter judged (telemetry), if any */
        std::optional<SensorSample> judged;
        /** the filter's verdict on the judged reading: accepted, and the short reason */
        bool accepted = false;
        std::string verdict;
        /** a fresh reading taken for the dashboard, used only when nothing was judged */
        std::optional<SensorSample> live;
};

/**
 * Fill in a row's health, range and verdict. The judged reading is shown
 * with its verdict, never a newer live one; a live reading is shown raw
 * (no verdict); with neither the row is Idle.
 */
void chooseSensorReading(SensorReadout& readout, const SensorEvidence& evidence);

/** Everything one frame shows. Poses are inches. */
struct Snapshot {
        float x = 0;
        float y = 0;
        /** compass degrees, any range (displayed wrapped to [0, 360)) */
        float heading = 0;

        /** "DISABLED", "AUTON" or "DRIVER" */
        std::string matchState = "DRIVER";
        /** "FIELD", "SWITCH", or empty when not connected */
        std::string connection;
        /** 0-100, or negative when unknown */
        int batteryPercent = 100;

        bool localizationConfigured = false;
        std::string estimator;
        std::string mode;
        std::string state;
        bool tracking = false;
        /** inches; negative when unknown */
        float positionSigma = -1;
        /** inches between raw odometry and the filter estimate; negative when unknown */
        float odometryOffset = -1;
        std::vector<SensorReadout> sensors;
        /** field walls; empty draws the default 140.4 in square */
        std::vector<mcl::Segment> field;

        std::size_t autonCount = 0;
        std::size_t autonIndex = 0;
        std::string autonName;
        std::string autonDescription;
        /** selection is frozen (autonomous is running) */
        bool autonLocked = false;
        /** the controller arrows are live (connected to a field and disabled) */
        bool controllerSelecting = false;
};

struct ViewConfig {
        /** robot footprint, inches */
        float robotWidth = 15;
        float robotLength = 15;
};

enum class TouchTarget { None, Previous, Next };

class View {
    public:
        explicit View(ViewConfig config = {});

        /** draw a complete frame */
        void render(Framebuffer& buffer, const Snapshot& snapshot) const;

        /** what a tap at (x, y) does */
        TouchTarget hitTest(int x, int y) const;

    private:
        ViewConfig config_;

        void drawField(Framebuffer& buffer, const Snapshot& snapshot) const;
        void drawHeader(Framebuffer& buffer, const Snapshot& snapshot) const;
        void drawPose(Framebuffer& buffer, const Snapshot& snapshot) const;
        void drawLocalization(Framebuffer& buffer, const Snapshot& snapshot) const;
        void drawAutons(Framebuffer& buffer, const Snapshot& snapshot) const;
};

/** Truncate text with ".." so it fits in maxWidth pixels. */
std::string fitText(const std::string& text, const Font& font, int maxWidth);

/** Format a number with one decimal, without "-0.0". */
std::string formatTenths(float value);

/** Wrap compass degrees to [0, 360) after rounding to tenths. */
float wrapHeading(float degrees);

/**
 * Name a sensor by the way it faces, from its yaw (compass degrees clockwise
 * from robot forward): FRONT within 45 degrees of forward, RIGHT from 45 up
 * to 135, LEFT from -135 (exclusive) to -45, and BACK otherwise.
 */
std::string directionLabel(float yaw);

} // namespace odyssey::dashboard

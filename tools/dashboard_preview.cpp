// Renders the brain-screen dashboard on a computer, pixel for pixel, as BMP
// images. Use it to check layout changes without a robot.
//
//   c++ -std=c++17 -O2 -Iinclude -Isrc/odyssey tools/dashboard_preview.cpp \
//       src/odyssey/dashboardview.cpp src/odyssey/framebuffer.cpp \
//       src/odyssey/dashboardfonts.cpp src/odyssey/mcl.cpp src/odyssey/pose.cpp \
//       -o dashboard_preview
//   ./dashboard_preview out/        # writes out/<scenario>.bmp
//   ./dashboard_preview out/ 2      # the same, scaled 2x (nearest neighbor)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "dashboardview.hpp"

namespace {

using namespace odyssey;
using namespace odyssey::dashboard;

bool writeBmp(const Framebuffer& buffer, const std::string& path, int scale) {
    FILE* file = std::fopen(path.c_str(), "wb");
    if (file == nullptr) return false;
    const int width = buffer.width() * scale;
    const int height = buffer.height() * scale;
    const int rowBytes = (width * 3 + 3) & ~3;
    unsigned char header[54] = {'B', 'M'};
    const auto put = [&](int offset, int value) {
        for (int i = 0; i < 4; i++) header[offset + i] = static_cast<unsigned char>(value >> (8 * i));
    };
    put(2, 54 + rowBytes * height);
    put(10, 54);
    put(14, 40);
    put(18, width);
    put(22, height);
    header[26] = 1;
    header[28] = 24;
    put(34, rowBytes * height);
    std::fwrite(header, 1, sizeof(header), file);
    std::vector<unsigned char> row(rowBytes, 0);
    for (int y = height - 1; y >= 0; y--) { // BMP rows run bottom-up
        for (int x = 0; x < width; x++) {
            const std::uint32_t pixel = buffer.pixel(x / scale, y / scale);
            row[x * 3] = pixel & 0xFF;
            row[x * 3 + 1] = (pixel >> 8) & 0xFF;
            row[x * 3 + 2] = (pixel >> 16) & 0xFF;
        }
        std::fwrite(row.data(), 1, row.size(), file);
    }
    return std::fclose(file) == 0;
}

/** four sensors facing the walls, read from a pose with the real raycaster */
std::vector<SensorReadout> sensorsAt(float x, float y, float heading,
                                     const std::vector<SensorHealth>& health) {
    const char* labels[] = {"FRONT", "RIGHT", "BACK", "LEFT"};
    const float yaws[] = {0, 90, 180, -90}; // compass degrees, clockwise from forward
    const float offsets[][2] = {{0, 6}, {6, 0}, {0, -6}, {-6, 0}};
    const mcl::FieldModel field = mcl::FieldModel::rectangle(-70.2f, 70.2f, -70.2f, 70.2f);
    const Pose pose(x, y, (90.0f - heading) * 3.14159265f / 180.0f);
    std::vector<SensorReadout> readouts;
    for (std::size_t i = 0; i < health.size(); i++) {
        mcl::SensorModel model;
        model.offsetX = offsets[i % 4][0];
        model.offsetY = offsets[i % 4][1];
        model.yawDegrees = yaws[i % 4];
        SensorReadout readout;
        readout.label = i < 4 ? labels[i] : "S" + std::to_string(i + 1);
        readout.health = health[i];
        readout.verdict = health[i] == SensorHealth::Rejected ? "GATED" : "";
        readout.rangeInches = mcl::expectedRange(pose, model, field);
        const float c = std::cos(pose.theta);
        const float s = std::sin(pose.theta);
        readout.originX = pose.x + model.offsetY * c + model.offsetX * s;
        readout.originY = pose.y + model.offsetY * s - model.offsetX * c;
        if (health[i] == SensorHealth::Rejected) readout.rangeInches *= 0.55f; // something in the way
        readout.hasRay = health[i] == SensorHealth::Accepted || health[i] == SensorHealth::Rejected ||
                         health[i] == SensorHealth::Raw;
        if (readout.hasRay && readout.rangeInches > model.maximumRange) {
            readout.health = SensorHealth::NoObject; // beyond what a V5 sensor can see
            readout.hasRay = false;
        }
        readout.endX = readout.originX + readout.rangeInches * std::cos(pose.theta + mcl::sensorYawRadians(model));
        readout.endY = readout.originY + readout.rangeInches * std::sin(pose.theta + mcl::sensorYawRadians(model));
        readouts.push_back(readout);
    }
    return readouts;
}

Snapshot disabledOnField() {
    Snapshot snapshot;
    snapshot.x = -34.6f;
    snapshot.y = -41.2f;
    snapshot.heading = 32.5f;
    snapshot.matchState = "DISABLED";
    snapshot.connection = "FIELD";
    snapshot.batteryPercent = 87;
    snapshot.localizationConfigured = true;
    snapshot.estimator = "KALMAN";
    snapshot.mode = "CORRECTION";
    snapshot.state = "TRACKING";
    snapshot.tracking = true;
    snapshot.positionSigma = 0.4f;
    snapshot.odometryOffset = 1.2f;
    snapshot.sensors = sensorsAt(snapshot.x, snapshot.y, snapshot.heading,
                                 {SensorHealth::Accepted, SensorHealth::Accepted,
                                  SensorHealth::Rejected, SensorHealth::Accepted});
    snapshot.autonCount = 5;
    snapshot.autonIndex = 1;
    snapshot.autonName = "Right Rush";
    snapshot.autonDescription = "6 rings + ladder touch";
    snapshot.controllerSelecting = true;
    return snapshot;
}

Snapshot autonomousRunning() {
    Snapshot snapshot = disabledOnField();
    snapshot.x = 12.0f;
    snapshot.y = -8.5f;
    snapshot.heading = 271.0f;
    snapshot.matchState = "AUTON";
    snapshot.controllerSelecting = false;
    snapshot.autonLocked = true;
    snapshot.state = "DEGRADED";
    snapshot.tracking = false;
    snapshot.sensors = sensorsAt(snapshot.x, snapshot.y, snapshot.heading,
                                 {SensorHealth::Accepted, SensorHealth::Rejected,
                                  SensorHealth::Accepted, SensorHealth::Accepted});
    return snapshot;
}

Snapshot bareRobot() {
    Snapshot snapshot;
    snapshot.x = 0;
    snapshot.y = 0;
    snapshot.heading = 0;
    snapshot.matchState = "DRIVER";
    snapshot.batteryPercent = 18;
    return snapshot;
}

/** localization stopped: the sensors aren't read, so no readings or verdicts */
Snapshot localizationStopped() {
    Snapshot snapshot = disabledOnField();
    snapshot.state = "IDLE";
    snapshot.tracking = false;
    snapshot.positionSigma = -1;
    snapshot.odometryOffset = -1;
    snapshot.sensors = sensorsAt(snapshot.x, snapshot.y, snapshot.heading,
                                 {SensorHealth::Idle, SensorHealth::Idle, SensorHealth::Idle,
                                  SensorHealth::Idle});
    for (SensorReadout& sensor : snapshot.sensors) sensor.hasRay = false;
    return snapshot;
}

Snapshot stressed() {
    Snapshot snapshot = disabledOnField();
    snapshot.matchState = "DISABLED";
    snapshot.connection = "SWITCH";
    snapshot.x = -123.4f; // outside the field square
    snapshot.y = 1234.5f;
    snapshot.heading = -0.04f;
    snapshot.mode = "SHADOW";
    snapshot.state = "ODOM ONLY";
    snapshot.tracking = false;
    snapshot.positionSigma = -1;
    snapshot.sensors = sensorsAt(0, 0, 0,
                                 {SensorHealth::Offline, SensorHealth::Raw, SensorHealth::NoObject,
                                  SensorHealth::Accepted, SensorHealth::Accepted, SensorHealth::Raw});
    snapshot.autonCount = 12;
    snapshot.autonIndex = 11;
    snapshot.autonName = "Elimination Left Side Six Ring Ladder";
    snapshot.autonDescription = "a description far too long to fit on one line";
    return snapshot;
}

} // namespace

int main(int argc, char** argv) {
    const std::string directory = argc > 1 ? std::string(argv[1]) + "/" : "";
    const int scale = argc > 2 ? std::max(1, std::atoi(argv[2])) : 1;
    const std::pair<const char*, Snapshot> scenarios[] = {
        {"disabled", disabledOnField()},
        {"autonomous", autonomousRunning()},
        {"bare", bareRobot()},
        {"stopped", localizationStopped()},
        {"stressed", stressed()},
    };
    const View view;
    Framebuffer buffer(kScreenWidth, kScreenHeight);
    for (const auto& [name, snapshot] : scenarios) {
        view.render(buffer, snapshot);
        const std::string path = directory + name + ".bmp";
        if (!writeBmp(buffer, path, scale)) {
            std::fprintf(stderr, "could not write %s\n", path.c_str());
            return 1;
        }
        std::printf("wrote %s\n", path.c_str());
    }
    return 0;
}

# Localization API

Include `odyssey/api.hpp`. Localization is optional and has no effect until
configured and started. It runs one of two filters over the same distance
sensors, modes, and correction gates:

```cpp
enum class LocalizationEstimator { MONTE_CARLO, KALMAN };
```

`KALMAN` (the [extended Kalman filter](../explanation/kalman-filter.md)) is
the better choice for most robots. `MONTE_CARLO` (the
[particle filter](../explanation/monte-carlo-localization.md)) is the default
so existing configurations keep their behavior.

!!! warning "Validate in shadow mode first"
    `SHADOW` leaves every chassis motion on raw odometry while exposing the
    filter's estimate and telemetry for comparison. Move to `CORRECTION` only after the
    physical validation sequence consistently improves known-pose results.

!!! warning "Changed in 0.3.0"
    Every localization angle is now in degrees: sensor `yaw`, the sigmas,
    tolerances and gates in `mcl::Config`, `ekf::Config`, `mcl::MotionNoise`
    and `CorrectionConfig`, and the angles in `LocalizationStatus`. Sensor
    `yaw` is compass degrees clockwise from the robot's forward direction, so
    the left and right signs flip compared with 0.2.x, which used radians
    counterclockwise. Update existing mounts:

    | 0.2.x (radians, counterclockwise) | 0.3.0 (degrees, clockwise) |
    | --- | --- |
    | `.yaw = M_PI_2` (left) | `.yaw = -90` |
    | `.yaw = -M_PI_2` (right) | `.yaw = 90` |
    | `.yaw = M_PI` (back) | `.yaw = 180` |
    | `.yaw = 0` (front) | `.yaw = 0` |

    Convert angle settings you changed from their defaults the same way
    (multiply radians by 180 / π). `MotionNoise::translationFromRotation` is
    now inches per degree and `rotationFromTranslation` is degrees per inch.

## Lifecycle and pose selection

```cpp
bool configureLocalization(const LocalizationConfig& config);
bool startLocalization();
void stopLocalization();
bool resetLocalization();

void setLocalizationMode(LocalizationMode mode);
LocalizationMode getLocalizationMode();

std::optional<LocalizationConfig> getLocalizationConfig();

Pose getOdometryPose(bool radians = false);
Pose getLocalizedPose(bool radians = false);
Pose getLocalizationOutputPose(bool radians = false);
LocalizationStatus getLocalizationStatus();
```

`configureLocalization` returns `false` for an empty field, a particle filter
with no particles, or reconfiguration while running. `startLocalization`
allocates the PROS task once and initializes the filter at the current raw
pose. `stopLocalization` and
`DISABLED` both make the output raw odometry; disabled mode also skips filter
work. `resetLocalization` re-initializes the filter around raw odometry with
its configured starting uncertainty. `Chassis::setPose` calls it automatically, while the odometry reset
generation also protects direct free-function resets.

`getLocalizationConfig` returns a copy of the active configuration, or
`std::nullopt` before `configureLocalization` succeeds; the
[dashboard](dashboard.md) uses it to label, read, and draw each sensor.

`LocalizationStatus` reports angles in degrees: `odometryPose`,
`localizedPose` and `outputPose` are inches and compass degrees (like
`getPose(false)`), `sigmaTheta` is the heading's circular standard deviation,
and `odometryToLocalizedHeading` is the localized heading minus the odometry
heading in compass degrees, so it is positive when the localized pose points
clockwise of odometry.

`getOdometryPose` is always raw. `getLocalizedPose` is the filter's estimate.
`getLocalizationOutputPose` is what `Chassis::getPose` uses: raw in disabled and
shadow modes, or raw odometry composed with the latest accepted field-to-odometry
correction in correction mode.

In `CORRECTION` mode the driving pose only follows a Kalman re-acquisition
(after a collision, say) up to `CorrectionConfig::maximumTranslationCorrection`
(default 8 in): the service rejects any update whose estimate is further than
that from the pose it is currently driving, and keeps the correction already in
force. Raise it if collisions bigger than that should be corrected
automatically. `SHADOW` mode and `getLocalizedPose` always show the recovered
estimate.

## Configuration types

`LocalizationConfig` centralizes the estimator choice, update period, static
field segments, N distance sensors, pose-reset discontinuity limits,
correction gates, and telemetry, plus each filter's own parameters:
`filter` (`mcl::Config`: particle count, noise, ESS threshold, roughening)
and `kalman` (`ekf::Config`: noise, gates, latency, heading policy; see the
[defaults table](../explanation/kalman-filter.md#defaults)). Correction
gates apply to both filters except `minimumEffectiveSampleSizeRatio`, which
is particle-filter only. `LocalizationStatus` reports the active `estimator`;
`particleCount` and `effectiveSampleSize` are 0 for the Kalman filter.
Device pointers are non-owning and must remain alive while localization runs.

`mcl::FieldModel::rectangle(minX, maxX, minY, maxY)` creates the four inside-wall
segments. Additional static `mcl::Segment` values may be appended. Do not add
movable game objects to the map, and map only surfaces the distance sensors
actually see at their mounting height: a low element they can see over makes
readings longer than the map predicts, and the Kalman estimator's
re-acquisition reads that as a shifted robot. The Kalman estimator treats
collinear segments that meet end to end as one wall and ignores features
narrower than 2 × `cornerMargin`.

See [Monte Carlo localization](../explanation/monte-carlo-localization.md) for
the complete configuration example, defaults, conventions, tuning, telemetry,
and validation procedure.

![How optional localization joins Odyssey's raw odometry and selected driving pose](../assets/system-overview-material.svg){ .odyssey-diagram }

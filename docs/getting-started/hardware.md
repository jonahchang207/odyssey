# Hardware Setup

Odometry is only as good as the sensors feeding it. This page covers what to
build and how to measure it.

!!! abstract "Before you begin"
    You need a built drivetrain and a tape measure or calipers. Write down the
    wheel diameter, tracking-wheel offsets, track width, and drive RPM as you
    go; the [configuration page](configuration.md) uses all four.

## Recommended setups

In order of accuracy:

| Setup | Hardware | Accuracy |
| ----- | -------- | -------- |
| **1. Full tracking** | IMU + 1-2 vertical wheels + 1 horizontal wheel | Best — tracks sideways drift |
| **2. Standard** | IMU + 1 vertical tracking wheel | Great for most teams |
| **3. No extra hardware** | IMU only (drive encoders used automatically) | Good — degrades with wheel slip |
| **4. No IMU** | 2 parallel vertical tracking wheels | Good heading, needs careful build |

!!! note "What Odyssey does automatically"
    If you configure no vertical tracking wheels, `chassis.calibrate()`
    creates virtual ones from your drive motor encoders. If the IMU fails to
    calibrate three times in a row, the controller rumbles `---` and heading
    falls back to wheel-based tracking (which needs two parallel wheels —
    drive encoders count).

## Tracking wheel construction

- Use a **small omni wheel** (2" or 2.75") on a **V5 Rotation sensor** —
  rotation sensors are far more accurate than the old ADI shaft encoders.
- The wheel must be **spring- or rubber-band-loaded into the floor** so it
  never loses contact. A tracking wheel that bounces is worse than none.
- Mount it as **close to the center of the robot** as practical. Offsets
  are handled in software, but smaller offsets amplify measurement error
  less.
- Keep it **perfectly parallel** (vertical wheel) or **perpendicular**
  (horizontal wheel) to the drive direction. A 2° mounting skew causes ~3.5%
  systematic error.

### Vertical vs horizontal wheels

- A **vertical** wheel rolls when the robot drives forward/backward. It
  measures forward travel.
- A **horizontal** wheel rolls when the robot moves sideways (it is mounted
  90° to the drive wheels). It measures sideways drift — what happens when
  your robot gets bumped, arcs fast, or has worn omnis. If you skip it, the
  odometry assumes the robot never slides sideways.

![Top-down robot showing tracking wheel orientation, measurement direction, and offset signs](../assets/tracking-wheel-layout-material.svg){ .odyssey-diagram }

!!! warning "Offset signs describe position, not encoder direction"
    A wheel mounted left of center has a negative vertical offset even if its
    sensor port must also be reversed. Offset sign and encoder direction solve
    different problems.

## Measurements you will need

Measure these carefully — they go straight into your configuration:

1. **Wheel diameter.** Wheels are not the size on the box. Use the
   `odyssey::Omniwheel` constants (e.g. `NEW_275 = 2.75`, `NEW_2 = 2.125`),
   or better, measure: drive the robot exactly 100 inches and scale the
   diameter by `actual / reported`.
2. **Tracking wheel offsets.** The signed distance from the **tracking
   center** (the point midway between the drive wheels, on the centerline)
   to each tracking wheel:
    - vertical wheels: **negative = left** of center, **positive = right**
    - horizontal wheels: **negative = behind** center, **positive = in front**
3. **Track width.** Center of the left wheels to the center of the right
   wheels.
4. **Drive RPM.** The wheel rpm after external gearing. E.g. blue (600 rpm)
   motors with a 36:48 gear-down = `600 * 36 / 48 = 450`.

## Encoder direction check

Push the robot **forward**: every vertical tracking wheel must count **up**.
Push it **to the right**: every horizontal wheel must count **up**. If one
counts down, reverse it in the sensor constructor:

```cpp
pros::Rotation verticalEncoder(-11); // negative port = reversed
```

!!! danger "Check the horizontal wheel by pushing sideways, not by spinning"
    A backwards horizontal wheel plus a flipped offset sign looks perfect
    when spinning in place and driving straight, then breaks the pose
    whenever the robot turns while driving. Only the sideways push reveals
    it. See [Verifying odometry accuracy](../tutorials/tuning.md#verifying-odometry-accuracy).

<div class="odyssey-next" markdown>

<p><strong>Measurements recorded?</strong><br>Turn the motors, sensors, dimensions, and controller defaults into a chassis.</p>

[Continue to configuration →](configuration.md)

</div>

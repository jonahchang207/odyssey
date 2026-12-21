# Brain Screen & Auton Selector

Odyssey ships a brain-screen dashboard with a built-in auton selector. One call
in `initialize()` gives you a live field map, the pose, every distance sensor's
reading, match state, battery, and a way to pick your autonomous routine from
the screen or the controller.

![The Odyssey dashboard on the V5 Brain: field map with robot and sensor rays, pose, localization, distance sensors, and the auton selector](../assets/dashboard.png){ .odyssey-diagram .odyssey-screen }

## Set it up

Write each autonomous routine as a function, list them in `startDashboard`,
and run the selected one from `autonomous()`:

```cpp
void rightRush() { /* ... */ }
void leftSafe() { /* ... */ }
void skills() { /* ... */ }

void initialize() {
    odyssey::startDashboard({
        {"Right Rush", rightRush, "6 rings + ladder touch"},
        {"Left Safe", leftSafe},
        {"Skills", skills, "60 s routine"},
    });
    chassis.calibrate();
    // ...configure localization, etc.
}

void autonomous() { odyssey::runSelectedAuton(); }
```

Call `startDashboard` **first**, before `chassis.calibrate()`, so the screen
comes up immediately instead of after the IMU's ~3 second calibration. The
description is optional.

## Choosing an auton

- **On the brain:** tap the `<` or `>` buttons beside the auton name. Taps
  work at any time except while autonomous is running.
- **On the controller:** while the robot is connected to a field or
  competition switch **and disabled** (sitting on the field before a match),
  press **left** or **right** on the master controller's arrow pad. The
  buttons and the `AUTON 2 OF 5` line turn cyan to show the controller is
  live, and the controller's own screen shows the selection:

    ```text
    AUTON 2/5
    Right Rush
    ```

    The arrows do nothing at any other time, so they stay free for driver
    control. When the robot leaves the disabled state the dashboard clears
    those two controller lines.

Either way the list wraps around from the last auton to the first. If a micro
SD card is inserted, the selection is saved to `odyssey_auton.txt` and restored
after a restart, so a brownout or program restart between matches doesn't
silently switch your auton. The position in the list is saved along with the
name, so two autons with the same name (a red and a blue "Rush") restore
correctly. If you reorder or rename autons, a saved selection falls back to the
first auton with its name.

## Reading the screen

**Field map (left).** The six-by-six tile grid and the walls, using your
localization map when one is configured. The robot is drawn to scale with its
front edge and heading in cyan. Each distance sensor draws a ray from its mount
to where it is reading: bright with a white dot when the filter used it, dim
when the filter rejected it. A robot whose pose is off the map is marked with a
cyan dot at the nearest edge, which usually means `setPose` isn't using field
coordinates.

**Header.** Match state (`DISABLED`, `AUTON`, `DRIVER`), the connection
(`FIELD` or `SWITCH`), and battery. The battery turns red below 25%.

**Pose.** X and Y in inches and heading in compass degrees (0 to 360): the same
pose `chassis.getPose()` returns and the motions drive on.

**Localization.** The filter (`KALMAN` or `MCL`), its mode, and its state, with a
cyan dot while `TRACKING`. One row per distance sensor, named by the way it
faces (`FRONT`, `RIGHT`, `BACK`, `LEFT`, numbered if two face the same way):

| Status | Meaning |
| --- | --- |
| `OK` | the filter used the reading |
| `GATED`, `ANGLE`, `CORNER`, ... | the filter rejected it, and why (see the [rejection reasons](../explanation/kalman-filter.md#gating)) |
| *(range only)* | a reading the filter hasn't judged: localization is off, `telemetryEnabled` is false, or the sensor is disabled (`model.enabled = false`) |
| `--` *(no range)* | localization isn't running (never started, or stopped), so the dashboard doesn't read the sensors |
| `NO OBJECT` | nothing within the sensor's range |
| `OFFLINE` | the sensor can't be read; check its cable and port |

Set `telemetryEnabled = true` in your `LocalizationConfig` to see the filter's
verdicts. The bottom line shows the filter's position uncertainty (`SIGMA`) and
how far its estimate is from raw odometry (`ODOM DIFF`).

**Auton selector.** `AUTON n OF m`, the name, and the description. It reads
`RUNNING` with dimmed arrows during autonomous.

## Options

```cpp
odyssey::startDashboard(autons, {
    .robotWidth = 14,            // footprint drawn on the map, inches
    .robotLength = 16,
    .controllerSelection = true, // controller arrows while field-disabled
    .controllerDisplay = true,   // mirror the selection on the controller
    .rememberSelection = true,   // save the selection to the SD card
    .refreshMs = 100,            // screen redraw period
});
```

`pauseDashboard()` stops drawing and input so you can use the screen yourself.
It waits for the dashboard to finish the frame in progress, so you can draw as
soon as it returns. If the auton was showing on the controller, the dashboard
clears those two lines first (this can take about a quarter of a second); the
call gives up after half a second if the dashboard doesn't answer. It holds
nothing while it waits, so it is safe to call from any competition task.
`resumeDashboard()` brings it back. `getSelectedAuton()` and `selectAuton(i)`
read and set the selection from code.

!!! warning "The dashboard owns the brain screen"
    Don't use LLEMU (`pros::lcd`), LVGL, or other `pros::screen` drawing while
    the dashboard is running; they would draw over each other. Pause the
    dashboard first.

## How it draws

The dashboard renders each frame into its own 480×240 buffer and copies it to
the screen in one call, so nothing flickers. It never uses PROS's screen text
functions, which allocate a string on every call without freeing it. It runs on
a task below the odometry and motion tasks, so drawing never delays control.

The same drawing code runs on a computer: `make -C tests preview` writes
pixel-exact BMP renders of sample screens to `tests/preview/`, which is how the
image above was made.

<div class="odyssey-next" markdown>

<p><strong>Want the exact signatures?</strong><br>The API reference lists every dashboard and selector function.</p>

[Open the Dashboard API →](../api/dashboard.md)

</div>

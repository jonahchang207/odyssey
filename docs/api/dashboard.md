# Dashboard & Auton Selector

Include `odyssey/api.hpp`. For a walkthrough with a screenshot, see
[Brain Screen & Auton Selector](../tutorials/dashboard.md).

## Dashboard functions

```cpp
bool startDashboard(std::vector<Auton> autons = {}, DashboardConfig config = {});
bool runSelectedAuton();
std::size_t getSelectedAuton();
bool selectAuton(std::size_t index);
void pauseDashboard();
void resumeDashboard();
```

| Function | Behavior |
| --- | --- |
| `startDashboard` | Starts the screen task and the selector. Call first in `initialize()`. Returns `false` (and changes nothing) if already running |
| `runSelectedAuton` | Runs the selected routine on the calling task; call from `autonomous()`. `false` if the dashboard isn't started, there are no autons, or the routine is empty |
| `getSelectedAuton` | Index of the selection (0 before start or with no autons) |
| `selectAuton` | Selects by index, exactly as a tap would (the screen, controller, and SD card follow). `false` if not running or out of range |
| `pauseDashboard` / `resumeDashboard` | Stop and restart drawing and input; the selection is kept. `pauseDashboard` waits, holding nothing, until the dashboard has stopped and released the controller lines: normally under a frame, but up to about a quarter of a second when it was showing the auton on the controller (to respect the controller's write rate). Nothing is drawn after it returns. It gives up after half a second, so it can never hang, and it is safe to call from a competition task that the mode change may delete. Only a dashboard task starved that long (by a higher-priority task that never delays) makes it give up, and then one more frame and the controller clear may still land after it returns. It does nothing before `startDashboard`, and calling it again while paused returns at once. `resumeDashboard` redraws and ignores touches made while paused |

Selection rules:

- Brain screen taps change the auton any time except during autonomous under
  competition control.
- The master controller's left/right arrows change it only while connected to
  a field or competition switch and disabled. Presses are edge-detected
  independently, so the dashboard never consumes `get_digital_new_press`
  events your own code relies on.
- With `rememberSelection` and a micro SD card, the selection is saved to
  `/usd/odyssey_auton.txt` on every change and restored at start. The file
  holds the name on its first line and the index on its second. On restore the
  saved index is used when the auton at that index still has the saved name, so
  two autons can share a name (say, a red and a blue "Rush"). If the list has
  changed and the index no longer matches, the first auton with that name is
  selected, and a name that no longer exists leaves the default. An auton with an
  empty name is restored the same way, by its index. Files from
  before the index was added (name only) restore by name.

## `DashboardConfig`

```cpp
struct DashboardConfig {
    float robotWidth = 15;             // footprint on the field map, inches
    float robotLength = 15;
    bool controllerSelection = true;   // controller arrows while field-disabled
    bool controllerDisplay = true;     // show the selection on the controller
    bool rememberSelection = true;     // save/restore via the micro SD card
    std::uint32_t refreshMs = 100;     // redraw period (input is read every 20 ms)
};
```

The dashboard reads the localization configuration (map, sensor devices,
mounts) and picks up a configuration made after it starts, or changed by a
`stopLocalization()` / `configureLocalization()` / `startLocalization()`
cycle, on the next frame. A row is never labeled with another configuration's
sensor: for the frame in which the sensor list changes, localization is shown
as unavailable. It runs at `TASK_PRIORITY_DEFAULT - 2`.

The dashboard reads the distance sensors only through the running localization
service, never through the `pros::Distance` pointers in the configuration. While
localization isn't running (not started, or after `stopLocalization()`) it shows
`IDLE` and `--` for every sensor, and once `stopLocalization()` returns it
never touches the devices, so you may destroy them.

## `Auton`

```cpp
struct Auton {
    std::string name;              // shown on the brain and controller screens
    std::function<void()> routine; // the code to run in autonomous()
    std::string description = "";  // optional one-line note under the name
};
```

## `AutonSelector`

A fixed list of autons with one selected. The list is set when the selector is
constructed and never changes; the selection is atomic, so one task can change
it while another reads it.

```cpp
explicit AutonSelector(std::vector<Auton> autons = {});

std::size_t size() const;
bool empty() const;
const Auton& at(std::size_t index) const;

std::size_t selectedIndex() const;   // 0 when empty
const Auton* selected() const;       // nullptr when empty
bool select(std::size_t index);      // false if out of range
bool select(const std::string& name);// false if no auton has the name
void next();                         // wraps last -> first
void previous();                     // wraps first -> last
bool run() const;                    // false if empty or the routine is empty
```

`run()` calls the routine on the calling task and returns when it does.

## Related guides

- [Your first autonomous](../getting-started/first-autonomous.md)

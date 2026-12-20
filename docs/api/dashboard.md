# Dashboard & Auton Selector

Include `odyssey/api.hpp`.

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

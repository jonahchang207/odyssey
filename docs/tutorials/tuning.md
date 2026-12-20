# Tuning the PIDs

The default gains in the example get the robot moving, but every drivetrain
is different. Plan on 20-30 minutes with the robot on a field.

Use this guide after the robot can calibrate, report a believable pose, and run
the short motions from [Your First Autonomous](../getting-started/first-autonomous.md).
Tune on the same surface and with roughly the same robot weight you expect in a
match.

## How PID works (30-second version)

Each tick, the controller computes an output from the error
(target − current):

- **kP** (proportional) — the workhorse. Output proportional to error.
- **kI** (integral) — accumulates leftover error. Rarely needed on
  drivetrains; leave at 0 unless the robot consistently stops short.
- **kD** (derivative) — reacts to how fast the error is shrinking. Damps
  oscillation and overshoot.

## Tune angular first

Turning affects driving (moveToPoint uses both controllers), so tune the
angular controller first. Use a simple test routine:

```cpp
void autonomous() {
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 2000);
    chassis.waitUntilDone();
    pros::delay(1000);
    chassis.turnToHeading(0, 2000);
}
```

1. Set `kI = 0`, `kD = 0`, and start with the example `kP`.
2. Raise `kP` until the robot turns quickly and **oscillates slightly**
   around the target (overshoots, comes back, overshoots less...).
3. Raise `kD` until the oscillation just disappears. If the robot gets
   twitchy or grinds, `kD` is too high.
4. Repeat 2-3: you can usually push `kP` higher once `kD` is damping it.
5. Test with several angles (45°, 90°, 180°) — a tune that only works for
   90° turns has too little `kP` or too much `kD`.

## Then tune lateral

Same procedure with a drive test:

```cpp
chassis.setPose(0, 0, 0);
chassis.moveToPoint(0, 24, 4000);
```

Test at 24" and 48". Watch for:

- **Stops short, no oscillation** → raise `kP`.
- **Overshoots / wiggles at the end** → raise `kD` (or lower `kP`).
- **Jerks violently at the start** → lower the `slew` value in your lateral
  settings (it limits acceleration). If the start feels sluggish, raise it.

## Exit conditions

Once the gains are good, tighten the exit conditions to stop wasted time at
the end of motions:

| Field | Meaning | Make smaller when... | Make larger when... |
| ----- | ------- | -------------------- | ------------------- |
| `smallError` / `smallErrorTimeout` | "settled" window | motions end sloppy | motions hang at the end |
| `largeError` / `largeErrorTimeout` | "good enough" bailout | accuracy matters | speed matters |

A motion exits when error stays inside `smallError` for
`smallErrorTimeout` ms, **or** inside `largeError` for `largeErrorTimeout`
ms, **or** at the motion's overall timeout.

## Verifying odometry accuracy

Bad odometry looks exactly like a bad tune, so verify tracking before
blaming the PID:

Work through these in order. Each step assumes the previous one passed.

1. **Encoder directions.** Start at `(0, 0, 0)`. Push the robot straight
   forward 12": y must *increase*. Push it sideways to the right 12"
   without rotating: x must *increase*. If either moves the wrong way,
   reverse that sensor's port. **Never** fix a wrong direction by changing
   an offset sign — see the warning below.
2. **Offsets.** Run the [half-turn test](#calibrating-offsets-with-a-half-turn).
3. **Wheel diameter.** If distances are consistently a few percent off,
   drive an exact distance and scale the diameter by `actual / reported`.
4. **Everything together.** With the pose printed on the brain screen,
   **push the robot by hand** in a big square back to its start, turning at
   the corners and curving along one side. The pose should return to within
   ~1" and ~2°.

### Calibrating offsets with a half turn

Set the pose to `(0, 0, 0)`, then turn the robot in place exactly 180°
(either direction; use the printed heading). If the offsets are right the
pose stays at the origin. Otherwise read the shift and correct each wheel:

```text
true vertical offset   = configured vertical offset   - x / 2
true horizontal offset = configured horizontal offset - y / 2
```

The shift is twice the offset error, and it lands on a predictable axis:
vertical-wheel error moves the pose along x (the robot's starting right
side), horizontal-wheel error along y (its starting front). Repeat until a
half turn moves the pose less than ~0.25". The test assumes the robot pivots
about its tracking center; if it visibly shifts while turning, subtract the
real shift.

!!! warning "Full spins hide offset errors"
    A wrong offset makes the pose trace a small circle while the robot spins,
    and the circle closes after every full rotation. Ten clean spins in place
    therefore prove nothing about the offsets. Always test with a half turn.

!!! danger "Fine turning, fine driving straight, broken when doing both"
    This is the signature of a horizontal wheel that counts the wrong way
    **and** an offset whose sign was flipped to make turning look right. The
    two errors cancel exactly when spinning in place, and nothing moves the
    horizontal wheel when driving straight, so both tests pass. But any real
    sideways motion — the slide an omni drivetrain makes through every fast
    arc — is then tracked backwards, doubling the error instead of removing
    it. Fix it at the source: run the direction check in step 1, reverse the
    sensor port, put the physically measured offset back (negative = behind
    center), and rerun the half-turn test.

!!! tip "IMU scaling"
    Ten full spins *are* the right test for the IMU: if heading reads 3590°
    after exactly 10 physical rotations, your IMU under-reports by ~0.3%.
    Small IMU error is normal; tracking-wheel heading (two parallel wheels,
    no IMU) can actually beat a poorly-scaled IMU if your build quality is
    good. With wheel-based heading, ten spins calibrate the *distance
    between* the two parallel wheels instead: scale it by
    `reported heading / true heading`.

<div class="odyssey-next" markdown>

<p><strong>Motion stable and repeatable?</strong><br>Build smooth multi-point routes or look up every motion parameter.</p>

[Create a pure pursuit path →](pure-pursuit.md)

</div>

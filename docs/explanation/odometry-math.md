# The Odometry Math

This page derives the tracking algorithm in `src/odyssey/odometry.cpp`, whose
hardware-free math lives in `src/odyssey/odommath.cpp`. It is the arc-based
method described in 5225A's *Introduction to Position Tracking*, adapted to
Odyssey's conventions. You don't need this to use the library — it's here so
you can verify, debug, and extend it. `tests/odometry_tests.cpp` checks every
formula below against a simulated robot (`make -C tests test`).

For the user-facing picture first, see
[The Coordinate System](../getting-started/coordinates.md).

## Conventions

Internally (everything on this page):

- $\theta$ is in **standard math radians**: $0$ = facing $+x$,
  counterclockwise positive. (The user-facing API converts to compass
  degrees: $\theta_{compass} = 90° - \theta_{math}$.)
- Vertical wheel offsets $s_V$: negative = left of the tracking center,
  positive = right.
- Horizontal wheel offsets $s_H$: negative = behind the tracking center,
  positive = in front.
- The robot's local frame: $y$ = forward, $x$ = rightward.

The tracking loop runs every 10 ms. Each tick it computes the change in pose
and accumulates it.

## Step 1 — sensor deltas

For each tracking wheel, the distance traveled since the last tick:

$$\Delta V_i = V_i - V_i^{prev}, \qquad \Delta H_i = H_i - H_i^{prev}$$

## Step 2 — heading change

Preferred source: the IMU. Its rotation is clockwise-positive, so

$$\Delta\theta = -\operatorname{rad}(\text{imu} - \text{imu}^{prev})$$

If the IMU is absent (or returns an error this tick), heading comes from two
parallel wheels. Both vertical wheels measure the same forward translation
plus a rotation term that depends on their offset, so subtracting them
isolates the rotation:

$$\Delta\theta = \frac{\Delta V_1 - \Delta V_2}{s_{V1} - s_{V2}}$$

(For two horizontal wheels the sign flips: $\Delta\theta = \frac{\Delta H_2 - \Delta H_1}{s_{H1} - s_{H2}}$.)

## Step 3 — removing rotation from the wheel readings

When the robot rotates by $\Delta\theta$, a wheel mounted off-center sweeps
an arc even if the robot doesn't translate. A vertical wheel at rightward
offset $s_V$ moves **forward** by $s_V\,\Delta\theta$ under counterclockwise
rotation; a horizontal wheel at forward offset $s_H$ moves **left** by
$s_H\,\Delta\theta$. Subtracting these gives the robot's actual local
translation arcs:

$$\text{forward arc} = \Delta V - s_V\,\Delta\theta$$

$$\text{rightward arc} = \Delta H + s_H\,\Delta\theta$$

If two wheels of the same orientation exist, Odyssey averages their
estimates, which cancels some measurement noise.

## Step 4 — arc to chord

Over one tick the robot is modeled as moving along a circular arc of total
rotation $\Delta\theta$. The straight-line displacement (chord) of an arc of
length $L$ is:

$$\text{chord} = 2\sin\!\left(\frac{\Delta\theta}{2}\right)\frac{L}{\Delta\theta}$$

Applying this to both local axes:

$$\Delta y_{local} = 2\sin\!\left(\tfrac{\Delta\theta}{2}\right)\frac{\Delta V - s_V \Delta\theta}{\Delta\theta},
\qquad
\Delta x_{local} = 2\sin\!\left(\tfrac{\Delta\theta}{2}\right)\frac{\Delta H + s_H \Delta\theta}{\Delta\theta}$$

When $\Delta\theta = 0$ both reduce to the raw deltas (the limit of the
formula). The code uses the raw deltas whenever $|\Delta\theta| < 10^{-6}$,
where the chord factor rounds to exactly 1 anyway, to avoid dividing by
nearly zero.

## Step 5 — rotating into the field frame

The chord is oriented at the **average** heading of the tick,
$\bar\theta = \theta + \frac{\Delta\theta}{2}$ — this half-angle trick is
what makes the arc model exact for constant-curvature motion. With forward
unit vector $(\cos\bar\theta, \sin\bar\theta)$ and rightward unit vector
$(\sin\bar\theta, -\cos\bar\theta)$:

$$x \mathrel{+}= \Delta y_{local}\cos\bar\theta + \Delta x_{local}\sin\bar\theta$$

$$y \mathrel{+}= \Delta y_{local}\sin\bar\theta - \Delta x_{local}\cos\bar\theta$$

$$\theta \mathrel{+}= \Delta\theta$$

That's the whole algorithm — about 60 lines of real code.

## Error behavior (why the recommendations are what they are)

- **Errors compound through rotation.** A heading error of $\epsilon$
  radians misdirects all subsequent translation by $\approx \epsilon \times$
  distance. This is why the IMU (or careful two-wheel heading) matters most.
- **No horizontal wheel = blind to sideways motion.** $\Delta x_{local}$ is
  simply 0, so bumps and drift accumulate silently.
- **Offsets only matter while rotating.** An offset error $e$ adds
  $e\,\Delta\theta$ to the wheel's arc every tick, in the robot's rotating
  frame, so while spinning in place the pose traces a circle of radius $|e|$.
  The circle closes after each full turn and is widest after a half turn,
  where the pose has moved $2e$. That is why offsets are calibrated with a
  half turn, never with full spins. If the pose drifts while driving
  straight instead, the wheel diameter or mounting alignment is wrong. This
  separation is what makes the
  [calibration procedure](../tutorials/tuning.md#verifying-odometry-accuracy)
  work.
- **A reversed horizontal wheel can hide behind a flipped offset.** Reversing
  the wheel negates both its real-sideways term and its rotation term;
  flipping the offset sign negates the rotation term back. The pair is
  invisible in spins and straight drives but tracks every real sideways slide
  backwards. Check wheel direction by pushing the robot, before touching
  offsets.
- **Sensor dropouts are skipped, not differenced.** A tracking wheel that
  can't be read (`PROS_ERR`) is left out of that tick, and its first good
  reading afterwards only sets a new baseline, because a sensor that loses
  power restarts its count from zero.
- **Drive-motor wheels track each motor's change.** Averaging the motors'
  absolute positions would jump whenever one drops out or comes back with its
  encoder restarted: three motors at 200 in become two at 200 and one at 0,
  and the average falls by 67 in while staying a perfectly finite number.
  Instead each motor's change since the last tick is averaged, and a motor
  that returns only sets a new baseline, so it can't move the total. If it
  lost its encoder units with its power, they are set again first and it
  rejoins a tick later.
- **IMU gaps up to 100 ms are bridged.** One failed IMU read doesn't lose any
  rotation: the next good reading still holds everything the robot turned in
  between, and it is applied on that tick. A longer gap means the IMU
  rebooted and restarted from zero, so its first good reading only sets a new
  baseline. So does a change faster than the sensor can measure (its gyro
  tops out at 1000 deg/s), which can only be a reset. The IMU samples on its
  own 10 ms clock, not in step with the odometry loop, so one tick can hold
  two samples' worth of rotation; the rate check therefore allows 20 ms more
  than the tick's length, plus 1 degree. A jump smaller than that (about
  30 degrees in one tick) is taken as real rotation, so don't tare or set
  the IMU's rotation or heading yourself while odometry runs: change the
  heading with `setPose`. If a pair of wheels
  supplied the heading while the IMU was out, that heading is subtracted from
  the recovered rotation, so nothing is counted twice. While the gap lasts the
  robot's translation is still integrated at the old heading, so a bridged
  gap leaves a small position error that grows with its length (about
  0.05 in for one tick at 50 in/s while turning at 10 rad/s) even though the
  heading comes back exactly.

<div class="odyssey-next" markdown>

<p><strong>Applying the math on a real robot?</strong><br>The tuning guide turns each error pattern into a measurement to check.</p>

[Verify odometry accuracy →](../tutorials/tuning.md#verifying-odometry-accuracy)

</div>

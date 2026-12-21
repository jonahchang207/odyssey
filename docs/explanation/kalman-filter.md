# Kalman filter localization

Odyssey's extended Kalman filter (EKF) fuses odometry with V5 Distance
Sensors aimed at the field walls. Odometry is smooth and responsive but
drifts: wheel slip, a few percent of scale error, and every shove from
another robot accumulate forever. A distance sensor never drifts, but it is
noisy, slow, and easily blocked. The filter keeps odometry's smoothness while
the walls continuously pull its error back toward zero.

Like [Monte Carlo localization](monte-carlo-localization.md), it is an
optional layer: the 10 ms odometry loop is unchanged, raw odometry stays
available through `getOdometryPose()`, and nothing reaches the driving pose
unless you select correction mode.

## Why a Kalman filter

| | Kalman filter | Monte Carlo localization |
| --- | --- | --- |
| Work per update (4 sensors) | 4 raycasts and some 3×3 math | ~2000 raycasts (500 particles) |
| Output | deterministic, smooth | particle mean, jitters slightly |
| Uncertainty | explicit covariance | particle spread |
| Starting pose | must be known (`setPose`) | must be known (`setPose`) |
| Ambiguous poses | one hypothesis only | can hold several |

Both start from a known pose in Odyssey, so the particle filter's ability to
hold several hypotheses rarely matters. The EKF is the better choice for
most robots; MCL remains available for comparison and experiments.

## Configuration

Mount four V5 Distance Sensors facing the four walls, as far apart as your
build allows, with nothing of the robot in front of their windows. Then
configure localization after the chassis has calibrated:

```cpp
pros::Distance frontDistance(13);
pros::Distance rightDistance(14);
pros::Distance backDistance(15);
pros::Distance leftDistance(16);

void initialize() {
    chassis.calibrate();

    odyssey::LocalizationConfig localization;
    localization.estimator = odyssey::LocalizationEstimator::KALMAN;
    localization.mode = odyssey::LocalizationMode::SHADOW; // CORRECTION once verified
    localization.distanceSensors = {
        {&frontDistance, {.offsetX = 0, .offsetY = 6, .yawDegrees = 0}},
        {&rightDistance, {.offsetX = 6, .offsetY = 0, .yawDegrees = 90}},
        {&backDistance, {.offsetX = 0, .offsetY = -6, .yawDegrees = 180}},
        {&leftDistance, {.offsetX = -6, .offsetY = 0, .yawDegrees = -90}},
    };
    if (odyssey::configureLocalization(localization))
        odyssey::startLocalization();
}
```

Each mount is measured from the tracking center: `offsetX` to the right,
`offsetY` forward (inches), and `yawDegrees` clockwise from straight ahead in compass
degrees (front `0`, right `90`, back `180`, left `-90`). Measure them carefully; a mount that is off by half an inch puts
the same error into every correction from that sensor.

!!! warning "Use field coordinates"
    The default map, `mcl::FieldModel::rectangle(-70.2, 70.2, -70.2, 70.2)`,
    is the field's inside walls with `(0, 0)` at the center and `+y` away
    from your driver station. `chassis.setPose` must place the robot in that
    same frame, e.g. `chassis.setPose(-36, -62, 0)`, not `(0, 0, 0)` at your
    starting tile. Otherwise every reading disagrees with the map and is
    rejected. If your paths use another origin, shift the rectangle to match.

### From shadow to correction

1. **`SHADOW`** (the example's default): motions drive on raw odometry while
   `getLocalizedPose()` and `getLocalizationStatus()` show what the filter
   thinks. Park the robot at measured spots and compare. Drive routes and
   watch the filter hold position while odometry drifts.
2. **`CORRECTION`**: the driving pose follows the filter through the gates in
   `localization.correction`. By default (`requireStationary = true`)
   corrections are applied while the robot is stopped, at most 0.5" per
   update, and then held while it drives, so a correction never lands in the
   middle of a PID motion. The filter itself keeps tracking while moving, so
   the moment the robot stops, the pose snaps toward an estimate that is
   already current. Set `requireStationary = false` for continuous
   correction once you trust it, and consider a smaller
   `maximumTranslationStep` so corrections stay gentle mid-motion.

`updatePeriodMs` (50 ms by default) should not be faster than the sensors
refresh, or the filter re-fuses the same reading as if it were new. Turn on
`telemetryEnabled` to see each sensor's range, predicted range, residual,
and rejection reason (`OBLIQUE_INCIDENCE`, `NEAR_CORNER`, `RESIDUAL_GATE`,
and the hardware checks). `RESIDUAL_GATE` also marks a reading that matches
what its sensor is known to read off the map (see
[re-acquisition](#re-acquisition-after-a-collision)).

## Research conclusions

1. The [VEX V5 Distance Sensor guide](https://kb.vex.com/hc/en-us/articles/360050696511-Using-the-Distance-Sensor-with-VEX-V5)
   gives a 20–2000 mm range with approximately ±15 mm accuracy below 200 mm
   and approximately 5% above. The default measurement noise is exactly that:
   $\sigma = \max(0.6'',\ 0.05\,r)$.
2. The [PROS 4 Distance API](https://pros.cs.purdue.edu/v5/pros-4/classpros_1_1v5_1_1Distance.html)
   reports confidence (0–63) only beyond 200 mm, `9999` for no object, and
   `PROS_ERR` on failure. Readings are validated exactly as for MCL.
3. Thrun, Burgard, and Fox's [*Probabilistic Robotics*](http://www.probabilistic-robotics.org/)
   (EKF localization, chapter 7) gives the structure used here: an odometry
   motion model linearized about the current estimate, and a range
   measurement model linearized about the predicted pose.
4. Independent scalar measurements can be fused one at a time, relinearizing
   after each. This avoids inverting a matrix and lets every reading be gated
   on its own.
5. The covariance update uses the
   [Joseph form](https://en.wikipedia.org/wiki/Kalman_filter), which stays
   symmetric positive definite under rounding and stays correct when the
   gain is deliberately modified, as it is for heading below.
6. The public [NlGanma/vex-v5-localization](https://github.com/NlGanma/vex-v5-localization)
   project (LemLib odometry + MCL + EKF with four distance sensors) was
   reviewed for field lessons; no code was copied. Its conclusions shaped the
   defaults: keep heading on the IMU rather than the walls, commit
   corrections while stopped, and gate aggressively. Its EKF fuses the
   particle filter's pose instead of the ranges, so the per-ray model below
   is Odyssey's own.

## The filter

Configuration angles are degrees, like the rest of the public API. The
filter converts them once, and all of its math uses inches and standard math
radians (`ekf::Filter::pose()` and the covariance are in radians too).

### State

$$\mathbf{x} = (x,\ y,\ \theta), \qquad P = \operatorname{cov}(\mathbf{x})\ (3\times3)$$

`resetLocalization()` (called by `Chassis::setPose`) sets $\mathbf{x}$ to
the odometry pose and $P$ to the configured initial sigmas.

### Prediction

Each update takes the odometry motion since the previous one as a relative
pose $(f, r, \Delta\theta)$: the displacement along the robot's forward and
rightward axes *at the start of the step*, and the heading change
(`mcl::deltaBetween`). Composing it at the starting heading is exact, however
much the robot turned during the step:

$$x' = x + f\cos\theta + r\sin\theta, \qquad
y' = y + f\sin\theta - r\cos\theta, \qquad
\theta' = \theta + \Delta\theta$$

A heading error swings the whole displacement, which is what the Jacobian
captures:

$$F = \begin{pmatrix} 1 & 0 & -\Delta y \\ 0 & 1 & \Delta x \\ 0 & 0 & 1 \end{pmatrix},
\qquad P' = F P F^\top + Q$$

$Q$ grows with motion (the same four-term model as MCL, with tighter
defaults) plus a random walk proportional to elapsed time, so a parked
robot's uncertainty never collapses to zero and a bump can still be
accepted.

### Measurement model

A sensor at robot-frame offset $(o_x, o_y)$ (right, forward) with math-frame
yaw offset $\psi$ (counterclockwise radians, which is the configured `yawDegrees`
negated and converted: a sensor at `yawDegrees = 90` has $\psi = -\pi/2$) has its ray origin $\mathbf{o}$ and unit direction $\mathbf{d}$:

$$\mathbf{o} = \begin{pmatrix} x + o_y\cos\theta + o_x\sin\theta \\ y + o_y\sin\theta - o_x\cos\theta \end{pmatrix},
\qquad \mathbf{d} = \begin{pmatrix}\cos(\theta+\psi) \\ \sin(\theta+\psi)\end{pmatrix}$$

The raycast finds the nearest wall. With that wall written as
$\mathbf{n}\cdot\mathbf{q} = c$, the expected range is

$$h(\mathbf{x}) = \frac{c - \mathbf{n}\cdot\mathbf{o}}{\mathbf{n}\cdot\mathbf{d}}$$

and differentiating gives the Jacobian exactly, with no numerical
differencing:

$$\frac{\partial h}{\partial x} = -\frac{n_x}{\mathbf{n}\cdot\mathbf{d}}, \qquad
\frac{\partial h}{\partial y} = -\frac{n_y}{\mathbf{n}\cdot\mathbf{d}}, \qquad
\frac{\partial h}{\partial \theta} = -\frac{\mathbf{n}\cdot\partial_\theta\mathbf{o} + h\,\mathbf{n}\cdot\partial_\theta\mathbf{d}}{\mathbf{n}\cdot\mathbf{d}}$$

`tests/ekf_tests.cpp` checks these against finite differences of the raycast.

### Measurement noise

$$R = \max(\sigma_{min},\ k\,h)^2 + (\dot h\,\tau)^2$$

The first term is the sensor's accuracy. The second accounts for latency:
while the range is changing at $\dot h$ (from the odometry velocity
projected through the Jacobian), a reading describes where the wall was
$\tau$ seconds ago. Driving straight at a wall makes that reading count far
less; sliding along the wall does not.

### Gating

A reading is used only if every check passes, in this order:

1. **Hardware checks** shared with MCL: valid sensor, finite range inside
   its limits, enough confidence beyond 200 mm.
2. **The ray hits a wall within the sensor's range.**
3. **Incidence:** the ray meets the wall within `maximumIncidenceAngleDegrees`
   (45°) of perpendicular. Oblique returns are unreliable and very sensitive
   to heading.
4. **Corners:** the hit is at least `cornerMargin` (3") from the end of the
   wall, where a small pose error would change which wall is hit. Collinear
   segments that meet end to end count as one wall, so a wall split into
   tile-length pieces has no dead zones at the joins; a segment meeting the
   wall at an angle still marks a corner. A feature narrower than
   2 × `cornerMargin` is never fused, because a small pose error moves the
   ray off it entirely.
5. **Residual:** $|z - h| \le$ `maximumResidual` (12").
6. **Innovation:** $\nu^2 / S \le$ `innovationGate`, with
   $S = HPH^\top + R$. The default 6.63 rejects 1% of good readings and
   nearly everything that is not a wall, such as a robot parked in the beam.

### Update

For each accepted reading, in turn:

$$K = P H^\top / S, \qquad \mathbf{x} \leftarrow \mathbf{x} + K\nu, \qquad
P \leftarrow (I - KH)P(I - KH)^\top + K R K^\top$$

### Heading policy

The IMU heading is usually better than walls can resolve: a sensor
mounted a degree off, or a wall that is not quite square, would bias it. By
default (`correctHeading = false`) the heading row of $K$ is zeroed. Heading
stays in the state and in $P$, so its uncertainty still widens $S$ and
down-weights oblique or far readings; only its value is left to odometry.
Because the Joseph form holds for any gain, $P$ stays exact.

Since nothing shrinks it in this mode, heading uncertainty grows with turning
and time, as an IMU's real error does: past 7° after about 2.6 minutes
of nonstop 3 rad/s turning. That growth correctly widens $S$ and the position
covariance, but the heading itself never changes, so the angular-spread
correction gate (`correction.maximumSigmaThetaDegrees`) applies only when
`correctHeading` is on. The position-spread gates still guard every
correction.

### Re-acquisition after a collision

A hard shove can move the robot further than the gates allow while $P$ is
small, and then every reading on the shifted axis would be rejected. Widening
$P$ alone cannot help once the error exceeds `maximumResidual`, because that
limit is fixed. Obstacles only ever make a reading *shorter*, so a long
reading is the sign that the estimate, not the world, is wrong, and a real
shift looks like a specific pattern: two facing sensors (on opposite walls)
gated together, one reading long and one short, by the same amount.

If that pair is seen for `recoverySteps` updates in a row, the filter moves
the estimate by the shift the pair implies (a least-squares fit when several
pairs disagree in direction, such as two axes at once) and adds the initial
uncertainty back to $P$, and the walls pull it in from there. Heading is
never moved. A pair has to be consistent to count: the two gradients must
point within 20° of opposite, and the shifts they imply must agree within 2
measurement sigmas of their combined range noise. A looser tolerance would
let unrelated readings pass at long range (3 sigma is 8.5 in with both walls
40 in away), such as one sensor seeing over a low element while a partner
robot blocks the other.

The shift also has to be steady, and each direction (within 20°, either way
round) is judged on its own. Pairs along it must be seen on every one of the
`recoverySteps` updates, including the last, and agree with each other within
what noise explains (2 sigma of the difference of two such distances); a pair
that disagrees, or an update with pairs but none along it, starts that
direction's count again. So a partner robot driving about never accumulates,
and neither does a robot crossing a beam for fewer than `recoverySteps`
updates. An update with no pair at all and nothing fused (whatever it read:
gated, blocked or out of range) says nothing against any direction: it counts toward the window
without breaking a direction's count, so a pair that shows only on alternate
updates still recovers. A pair on the other axis that comes and goes (a
reading near its gate, a sensor leaving its range) doesn't disturb a
direction that is counting. Once a direction makes the count, the
estimate jumps by the least-squares shift over every pair of every direction
that made it, which also averages out range noise; a direction still short of
it waits for the next re-acquisition. Each pair counts only what fusions
haven't corrected since its own update, so another wall that pulls the
estimate part of the way during the window isn't applied twice, while
driving (which moves the robot and the estimate alike) leaves the shift as
it was.

So an obstacle beside one sensor, or two unrelated readings on different
axes, never moves the estimate, however long it lasts, and neither does a
robot passing quickly through a beam. The steady-shift check alone can't
reject a partner robot that stands still or creeps in front of one sensor
while the facing sensor reads long, say over a low element: that changes no
faster than a real shift.

The filter catches that case by remembering what each sensor reads off the
map. While a fused reading along the same direction (within 20°, either way
round) confirms the estimate, a sensor whose readings stay off the map by
the same amount for `recoverySteps` updates, at least gate-sized (about 2.6
sigma) on average, has an *anomaly*: something the map lacks, a robot in
front of it or a low element it sees over. A reading within noise of it (3
sigma of the difference of two readings) says nothing about the estimate. It
is gated rather than fused (telemetry shows `RESIDUAL_GATE`), so a partner
robot or a low element doesn't pull the estimate either, and a long one never
makes a facing pair. So a long reading that was there first, with the facing
wall agreeing, can't pair with a robot that turns up in front of the facing
sensor later, however long it stays or however slowly it creeps. A sensor
forgets its anomaly when a reading clearly away from it fuses, or after
`recoverySteps` updates of reading nearer the map than it (or not at all),
so one that sees the wall again fuses within about `recoverySteps` updates.

Only a known *long* reading is excluded from pairs. A short one may be a
robot the sensor knew that has since shoved this one and left, and the long
reading facing it then has nothing to explain it, so that collision still
recovers. The flip side is the one case still unprotected: a long reading
that appears while the facing sensor is *already* blocked, or on the same
update, looks exactly like a collision during a standoff, and can still
trigger a false jump after `recoverySteps` updates. A sensor whose readings
average inside the gate (a mounting offset a little off) isn't treated as
blocked, and keeps being fused.

!!! warning "Map only what the sensors see"
    The re-acquisition above assumes obstacles only ever shorten readings. Put
    only surfaces the distance sensors actually see at their mounting height
    in the map: a low element they can see over makes readings *longer* than
    the map predicts, which looks like a shifted robot. Learned anomalies
    only cover a long reading that holds while the facing wall agrees, and
    one off by less than the gate is still fused and pulls the estimate.

Two other cases do not move the estimate. A long reading gated within
`maximumResidual` while *nothing* fused only widens $P$, since there is no
second wall to measure a shift against. A window that runs `recoverySteps`
updates with no direction ready, such as pairs that a partner robot keeps
making disagree, also only widens $P$ rather than staying tight for good; a
direction still counting carries on and can still make the jump. A lone
long reading while the other walls agree, such as a person standing just
outside the field, counts for nothing.

!!! note "CORRECTION mode only follows recoveries up to 8 in"
    The localization service compares the filter's estimate with the pose it
    is currently driving (raw odometry plus the correction in force) and
    rejects the update, as `EXCESSIVE_TRANSLATION_CORRECTION`, when they are
    further apart than `correction.maximumTranslationCorrection` (default
    8 in). The existing correction stays in force. So after a 14 in collision
    the filter re-acquires, `getLocalizedPose` and `SHADOW` mode show the
    recovered estimate, but in `CORRECTION` mode the driving pose stays on
    the wrong odometry. This is the service's safety gate, not a filter
    limit; raise it if collisions bigger than that should be corrected
    automatically.

!!! note "Needs two facing sensors in range"
    Without a pair of facing sensors that can both see their walls from the
    true position, a shift beyond `maximumResidual` cannot be recovered
    automatically. Call `setPose` or `resetLocalization` instead.

### Numerical safety

$P$ is symmetrized after every operation and its variances are floored. If
the state or covariance ever becomes non-finite, the filter keeps the
odometry prediction and restarts its uncertainty rather than let NaN reach
the driving pose.

## Defaults

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `initialSigmaX` / `Y` / `Theta` | 1.0 / 1.0 / 2 | in, in, degrees at `setPose` |
| `motionNoise` | 0.02, 0.000873, 0.01, 0.0286 | per in, in per degree, per degree, degrees per in |
| `positionRandomWalk` | 0.2 | in per √s, even when stopped |
| `headingRandomWalkDegrees` | 0.115 | degrees per √s |
| `rangeSigmaMinimum` | 0.6 | in (V5: ±15 mm below 200 mm) |
| `rangeSigmaFraction` | 0.05 | of range (V5: 5% above 200 mm) |
| `rangeLatency` | 0.05 | s of sensor latency |
| `innovationGate` | 6.63 | 99% chi-square, one degree of freedom |
| `maximumResidual` | 12 | in |
| `maximumIncidenceAngleDegrees` | 45 | degrees |
| `cornerMargin` | 3 | in |
| `recoverySteps` | 5 | updates of a steady, consistent facing pair; 0 disables re-acquisition |
| `correctHeading` | false | walls correct position only |

The range noise comes straight from the sensor's specification, which is
conservative: it makes the filter lean on odometry and remove drift over
seconds rather than instantly. Once you have logged your own sensors against
a measured wall, lowering `rangeSigmaFraction` tightens tracking. Raising
`positionRandomWalk` lets the filter follow unmodeled pushes faster, at the
cost of a jumpier estimate while parked.

In the host test of 20 seconds of looping with 3% odometry scale error,
unseen sideways slip, and a steady shove across the field, raw odometry
drifts about 16" while the filter's error stays around 1.5" RMS.

## Tests

The core has no PROS dependency. `make -C tests test` runs it on a computer:
Jacobian against finite differences, exact prediction through combined turns
and drives, convergence, tracking through odometry drift, every gate
(including corners on split walls and T junctions), both heading policies, latency weighting, re-acquisition (shifts beyond the
gate, both axes, a turned robot, and the false-alarm cases), and covariance health over a long noisy run.

<div class="odyssey-next" markdown>

<p><strong>Ready to wire it up?</strong><br>The localization API covers configuration, modes, and telemetry.</p>

[Open the Localization API →](../api/localization.md)

</div>

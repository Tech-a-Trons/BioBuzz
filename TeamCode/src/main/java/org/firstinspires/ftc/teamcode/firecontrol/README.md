# BIOBUZZ Fire Control: Setup and Tuning Guide

This folder contains the FTC BIOBUZZ shot model, lookup table, live fire-control solver, flywheel controller, turret controller, tuners, and simulator.

Use this README as the main guide for the folder. The two alliance teleop subfolders contain their own controller maps; the tuning and physics rules are shared here.

## What the system does

The system uses the robot's current Pedro Pathing pose to estimate distance and direction to the active goal. It looks up flywheel RPM, hood position, and flight time for that distance, then predicts where the goal will be when the pollen arrives. In turreted teleop, the turret follows that predicted direction while the flywheel target and hood update from the same shot solution.

```mermaid
flowchart LR
    P[Pedro pose updates] --> G[Select active alliance goal]
    P --> V[Estimate translation and turn rate]
    G --> S[Find launcher-to-goal distance]
    V --> S
    S --> L[ShotLUT: RPM, hood, flight time]
    L --> M[Lead goal for robot motion and feed latency]
    M --> R[Refine distance and lookup values]
    R --> F[Flywheel target]
    R --> H[Hood target in turreted teleop]
    M --> T[Turret target heading and feedforward]
```

The lookup is a starting calibration. Verify it with your robot and field before relying on it in a match.

## Folder map

| File | Responsibility |
| --- | --- |
| `BioBuzzFireControl.java` | Connects Pedro poses, goal coordinates, launcher offsets, velocity estimates, and a moving-shot solution. |
| `BioBuzzGoalSelector.java` | Chooses the same-alliance upper/lower goal. It switches around midfield with hysteresis. |
| `ShotLUT.java` | Stores per-distance RPM, hood servo position, and flight time, with interpolation between entries. |
| `ShotParameters.java` | One interpolatable shot record. |
| `ShotTable.java` | Alternate simple distance-to-shot table used by the fire-control wrapper. |
| `ShotCalculator.java` | More general SOTM calculator with pose/velocity inputs, drag compensation, convergence, and confidence fields. |
| `BioBuzzFlywheelShooter.java` | Dual-motor RPM controller, voltage compensation, and target safety limits. |
| `BioBuzzTurret.java` | Turret angle tracking, servo lookup, rotation feedforward, PID, and dynamic hood command. |
| `Teleops/BioBuzzFlywheelTuner.java` | Driving tuner for manual RPM and kP adjustment, calibration points, and simulator comparison. |
| `TurretTeleops/BioBuzzTurretServoTuner.java` | Manually sweeps both turret servos to collect servo calibration points. |
| `ProjectileSimulator.java` | Java RK4 projectile model with drag and Magnus lift. |
| `FuelPhysicsSim.java` | Separate exploratory 3D game-element simulation; it is not the production SOTM lookup path. |
| `BioBuzzPollenSimulator.html` | Browser-based RK4 shot search, tilted HIVE geometry, trajectory visualization, validation, and CSV export. |
| `SIMULATOR_README.md` | How to run the browser simulator, interpret its output, and use its CSV. |
| `Teleops/` | Fixed-front-shooter alliance teleops and flywheel tuning documentation. |
| `TurretTeleops/` | Turreted alliance teleops and servo tuner documentation. |

## Units and coordinates

- Pedro field pose coordinates and launcher offsets are in **inches**.
- Pose headings and turret headings are in **radians** inside the solver; telemetry displays degrees.
- Flywheel table targets are in **RPM**.
- Hood values are **servo positions**, not degrees.
- Flight time is in **seconds**.
- `BioBuzzFlywheelTuner` measures distance from the launcher exit point to the active goal, not from robot center.
- `ProjectileSimulator` uses SI units internally (meters, kilograms, seconds).

`BioBuzzGoalSelector` is now the single source for goal coordinates. The cell centers are modeled at Y = 72 ± 9.4 in (81.4 in and 62.6 in), using the official 18.8-inch cell spacing around the nominal 144-inch field center. Alliance X coordinates average the previously used detailed coordinates. These are geometry-based estimates, not fresh measurements in your Pedro coordinate frame; verify them with CAD/field marks before match use. The official manual describes a bi-stable HIVE with one upward-facing CELL at a time and gives the 18.8-inch cell spacing in section 9.6.2 ([official FTC BIOBUZZ manual](https://ftc-resources.firstinspires.org/ftc/game/manual/)). The active HIVE is automatically selected based on which half of the field the robot is on and the alliance color selected in the separate Opmodes. The shooter is interlocked unless a valid table solution exists and the mapped launch angle is at most 85°.

## Live shot flow

### Goal selection and distance

After each follower update, the teleop automatically selects the HIVE (upper or lower cell) based on which half of the field the robot is on (using Y ≥ 72.0 with hysteresis), combined with the alliance color selected in the separate Opmodes (`BioBuzzBlueFireControlTeleOp` / `BioBuzzRedFireControlTeleOp`). Firing is enabled when a valid shot table solution exists and the inferred launch angle is at most 85°. Telemetry reports the selected CELL and the reason an interlock is blocking a shot.

The launcher position is calculated from robot-center pose and the configured offsets:

- Forward offset: `-1.43995 in` (36.574625 mm behind robot center).
- Left offset: `0.0 in`.

The offset is rotated by the robot heading before the distance and aim direction are calculated. Measure the offset to the **ball exit point** in CAD or on the robot. A wrong sign or wrong reference point causes consistent range and aim error.

### Dynamic movement compensation

`BioBuzzFireControl` estimates field translation and angular velocity from consecutive Pedro pose samples. It smooths the estimates with a 0.4 filter weight. Pose samples separated by more than 0.1 seconds reset the velocity estimate to zero for that update.

The shot solver accounts for launcher motion caused by both chassis translation and rotation around the robot center. It begins with the current launcher-to-goal distance, reads the table, then repeats the lead/range lookup up to three times. In simplified form:

```text
lead time = flight time + LOOP_AND_FEEDER_LATENCY_SECONDS
virtual goal = goal - launcher velocity × lead time
new distance = distance from launcher to virtual goal
```

The shared default latency is 0.32 seconds, roughly 70 ms of loop and pipeline delay plus the 250 ms gate/feed delay. Tune it only after stationary calibration. If shots trail in steady motion, increase latency in small steps; if they lead, decrease it. Test forward, reverse, and strafing motion separately. The active teleops block flywheel spin and feed unless the selected up-cell is on the robot's field half, a valid table solution exists, and the inferred launch angle is no more than 85°.

The first pose sample establishes a baseline and has no measured motion history. After a long loop gap the velocity estimate is reset, so a briefly less-compensated solution is expected. `BioBuzzFireControl` rejects non-finite inputs and estimates above 120 in/s.

### Flywheel and turret outputs

- The flywheel mechanism updates the RPM target each loop. It uses the provided valid fire-control solution when available; otherwise it can calculate from its follower and goal selector.
- In turreted teleop, `BioBuzzTurret` projects pose using velocity and latency, computes the goal bearing, adds angular feedforward to counter chassis rotation, and runs its turret PID controller.
- The turreted path sends the valid solution's hood position to the hood servo.
- Both fixed-front and turreted alliance teleops now command the hood from a valid shot solution. The fixed-front mode uses `HoodGate.setDynamicHoodPosition`, bypassing the older velocity-dip adjustment so the table’s 60–79° mapping reaches the servo unchanged.

## Current simulator lookup

`ShotLUT.createBioBuzzDefaultTable()` currently contains the 46 rows from `biobuzz-pollen-shot-lut (8).csv`, at 20 through 110 inches in 2-inch steps. The newly received `(8)` attachment matches those current rows; it does not contain a different centered table. The requested `pollen-shot-lut-centered.csv` is still needed before replacing these RPM/angle values and recalculating their flight times. The current CSV has distance, RPM, hood angle, tolerance percentages, and reachability, but no flight-time column.

- RPM range in the table: 2953.53 to 4064.74 RPM.
- Simulated launch angle range: 60° to 79°.
- Shooter code limit: 850 to 4400 RPM.
- The shooter limit is above the table maximum so the long-shot values are not clipped.
- CSV reachability is true for all 46 rows.
- `rpm_low_pct` and `rpm_high_pct` are not stored or used by the current `ShotLUT` API.
- The simulator-generated table is still the old `(8)` dataset until the centered CSV is supplied.

### Hood angle conversion

The current conversion retains the measured physical endpoints:

- 95° at the top maps to servo 0.00.
- 60° at the bottom maps to servo 0.40.
- Angles between those endpoints map linearly; the result is clamped to 0.00–0.40.

```text
hood position = clamp((95 - launch angle) / (95 - 60) × 0.40, 0.00, 0.40)
```

Examples: 79° maps to about 0.183; 60° maps to 0.400. Confirm that the servo endpoints and the physical hood angle still match your current hardware. Never assume a servo command itself is an angle.

### Lookup limitations to resolve during calibration

The table is based on simulated trajectories, not measured shots. The simulator reported that only 26 of 45 linearly interpolated midpoint shots passed its feasibility check. Some CSV RPM values also sit close enough to the simulation's lower feasibility boundary that rounding the values to two decimals can move a row slightly below that boundary.

The production map interpolates between table rows. Until the interpolated distances are revalidated or the table is recalibrated from measured shots, treat the table as a starting set of values. Test exact rows and points between rows. The CSV tolerance columns are not yet used to select a safer RPM inside the feasible band.

## Tuning order

Change one category at a time. Save the old value and record the distance, RPM, hood command, battery voltage, robot speed, and result for every shot.

### 1. Check localization, target, and launcher geometry

1. Confirm Pedro X/Y and heading against known field marks.
2. Confirm the alliance and upper/lower goal selected in telemetry.
3. Measure the launcher exit offset relative to robot center.
4. Compare the displayed launcher-to-goal distance with a tape/CAD measurement.
5. Fix coordinate axes, heading sign, target location, or launcher offset before changing RPM.

If distance is wrong, the shot table will be queried at the wrong point and the turret will aim at the wrong bearing.

### 2. Establish stationary shot values

1. Start with the robot stationary and the turret aimed at the selected goal.
2. Use the 20–110 inch simulator rows as candidate values.
3. Test exact table distances with the correct launcher-to-goal distance.
4. At each distance, record actual RPM, hood position, battery voltage, shot path, and whether the pollen clears the opening.
5. Repeat shots to separate consistent bias from random variation.
6. Apply small per-distance corrections only after confirming the same trend over repeated shots.

Do not tune latency or turret feedforward while stationary RPM/hood calibration is still changing.

### 3. Tune flywheel response

The current defaults in `BioBuzzFlywheelShooter` are:

| Setting | Default | Meaning |
| --- | ---: | --- |
| `kS` | 0.1 | Base power to overcome static friction. |
| `kV` | 0.000025 | Starting feedforward power per target degree/second; retune from measured RPM response. |
| `kP` | 0.000089 | Feedback power per degree/second of velocity error. |
| Reference voltage | 12.6 V | Nominal voltage used to scale motor power. |

The controller calculates nominal power as `kS + kV × target velocity + kP × velocity error`, then scales power by 12.6 V / measured battery voltage and clips it to 0–1. Voltage no longer changes the RPM target; the encoder feedback controls actual wheel speed. The encoder reports degrees/second; the code divides by 6 to show RPM. It reads the left flywheel motor when available, otherwise the right. Both motors are commanded with opposite signs.

In `Fire Control Flywheel Distance Tuner`:

- Left stick drives/strafe; right stick X turns.
- R2 spins the flywheel; L2 feeds a test pollen.
- D-pad up/down changes manual RPM by 25; right/left changes it by 5.
- R1/L1 changes kP by 0.000005.
- A and B save two calibration points; X clears them; Y resets requested RPM to 1350.
- The displayed two-point line is diagnostic only. It does not overwrite `ShotLUT`.
- Telemetry shows launcher distance, the simulator lookup RPM/hood for 20–110 inches, requested and voltage-compensated RPM, measured RPM, error, power, voltage, and saved point data.

Tune one gain at a time. If the target is reached slowly, inspect kV and available motor power. If RPM oscillates or overshoots, reduce kP. If the wheel does not start reliably, check kS. Make changes in small steps and recheck at multiple distances and battery voltages.

### 4. Calibrate hood travel

1. With the mechanism clear, verify servo 0.00 and 0.40 positions physically.
2. Measure the actual launch angle at several commands, especially both endpoints and the middle.
3. Update `HOOD_TOP_ANGLE_DEG`, `HOOD_BOTTOM_ANGLE_DEG`, or `HOOD_BOTTOM_SERVO_POSITION` in `ShotLUT` only from measured geometry.
4. Verify that increasing launch angle moves toward the intended top command.
5. Retest the same RPM/distance after changing hood mapping.

In turreted teleop, a valid shot solution commands the hood dynamically. The `SOTM Hood` telemetry is the requested servo value. Compare it to the actual hood position to catch linkage slip or servo direction errors.

### 5. Calibrate turret servo mapping

Run `Fire Control Turret Servo Tuner` with the turret clear of obstructions. Both turret servos receive the same command.

- D-pad up/down: +/−0.05.
- D-pad right/left: +/−0.01.
- X or B: 0.53 center/front.
- Y: 0.05 minimum.
- A: 1.00 maximum.

Measure actual turret angle at known command positions, then update `SERVO_LUT` in `BioBuzzTurret.java`. The tuner’s approximate angle is a rough display, not a substitute for measuring and recording the actual angle-to-position curve.

Check `TURRET_SIGN` if motion direction is reversed, `ZERO_OFFSET_DEG` if the forward reference is off, and `MIN_DEG`/`MAX_DEG` for safe travel. The current map is piecewise linear and has special wrap behavior near ±180°; validate that region at low power.

### 6. Tune turret tracking and motion feedforward

After static servo calibration:

1. Start with the robot stationary and tune P for responsive tracking.
2. Keep I at 0 initially. Add only enough D to limit overshoot.
3. Check the sign and magnitude of `ffRate` while rotating the chassis.
4. Test steady translation, strafing, and chassis rotation separately.
5. Tune `OMEGA_ALPHA` and `VEL_ALPHA` only if the velocity estimate is visibly noisy.
6. Tune shared latency last, using the same measured feed timing in both directions.

Turret PID defaults are P=2.0, I=0.0, D=0.5. Gains are public static settings and can be adjusted at runtime by code. Keep hands and tools clear while testing.

### 7. Verify dynamic movement

Test at low, steady speed first. Log pose, selected goal, launcher distance, target RPM, hood, turret angle, battery voltage, and shot result. Then test forward/backward motion, strafing, and chassis turns.

- Error that changes sign with travel direction usually points to latency, field-velocity sign, or odometry axes.
- Consistent distance/aim error while stopped usually points to target coordinates or launcher offset.
- Turret lag during chassis rotation points to turret feedforward/PID or angular velocity filtering.
- Correct aim but bad range points to RPM/hood, flywheel response, ball slip, or launcher physics.

The two alliance TeleOps refresh telemetry about every 100 ms. The physical controller and gamepad layouts are documented in `Teleops/README.md` and `TurretTeleops/README.md`.

## Driver telemetry

In both alliance fire-control TeleOps, valid solutions display SOTM RPM, RPM trim, hood command, and launcher-to-goal distance in inches. Turreted mode additionally displays turret angle. Both modes show goal and robot pose. The flywheel tuner displays the manual and simulated lookup values side by side.

If a solution is invalid, check the pose, selected goal, movement estimate, table range, and `BioBuzzFireControl` limits before tuning the flywheel.

## Updating the lookup from a new simulator CSV

1. Run and validate the browser simulator with the intended field geometry and orientation.
2. Confirm the CSV rows are reachable, then review RPM/hood values and midpoint interpolation behavior.
3. For each row, record distance (in), RPM, launch angle (degrees), and flight time (seconds) in the `simulatedRows` array.
4. If the CSV omits TOF, recalculate it using the matching simulator RPM and angle. Do not reuse TOF values from an older table.
5. Keep the hood servo endpoint conversion tied to measured hardware.
6. Check `BioBuzzFlywheelShooter.ABS_MAX_RPM` against the largest table target and actual hardware limits.
7. Compare the Java row count and distances with the CSV, then do stationary and moving shot checks.

The browser simulator currently performs its trajectory work in SI units and exports distance in inches. The robot lookup uses inches to match Pedro field coordinates.

## Current boundaries and cautions

- Simulated RPM and hood values are estimates; real pollen, slip, drag, ball condition, battery voltage, and mechanism wear change the outcome.
- The current lookup is sampled every 2 inches and does not encode the CSV's RPM tolerance band. The current `(8)` table has the lowest scoring RPM as its target, so small wheel-speed loss can cause a miss; the centered dataset is expected to provide the revised RPM values.
- Motion compensation depends on localization and a stable pose cadence.
- The flywheel tuner currently selects BLUE; change that setting before using it for RED field measurements.
- The fixed-front teleop does not currently send the computed hood position to the hood actuator. The turreted teleop does.
- `FuelPhysicsSim` is exploratory and is not the production shot lookup.
- `ProjectileSimulator` is a separate Java model. Keep its assumptions synchronized with the browser simulator if using it for independent checks.

## Related documents

- [Fixed-front alliance teleops and controls](Teleops/README.md)
- [Flywheel tuner procedure](Teleops/FLYWHEEL_TUNER_README.md)
- [Turret alliance teleops and servo tuner](TurretTeleops/README.md)
- [Browser simulator guide](SIMULATOR_README.md)
- [Browser Pollen simulator](BioBuzzPollenSimulator.html)

# BioBuzz Alliance TeleOps with Fire Control SOTM

For the full system and tuning guide, see the [firecontrol folder README](../README.md).

Official alliance TeleOp OpModes for FTC BioBuzz integrated with Shoot-On-The-Move (SOTM) **Fire Control**, designed for a **Single PS5 DualSense Controller (Driver 1)**.

## Included OpModes

[Open the browser Pollen simulator](../BioBuzzPollenSimulator.html)

- **`BioBuzzBlueFireControlTeleOp.java`**: Blue Alliance TeleOp (`"Blue Alliance FireControl TeleOp"`).
- **`BioBuzzRedFireControlTeleOp.java`**: Red Alliance TeleOp (`"Red Alliance FireControl TeleOp"`).
- **`BioBuzzAllianceFireControlTeleOp.java`**: Abstract base TeleOp with single-controller bindings and SOTM auto-aiming.
- **`BioBuzzFlywheelTuner.java`**: Interactive tuning OpMode (`"Fire Control Flywheel Distance Tuner"`) for multi-location field calibration, live kP adjustment, and automatic linear model fitting (RPM = slope × distance + intercept). See [FLYWHEEL_TUNER_README.md](FLYWHEEL_TUNER_README.md).

---

## Robot Configuration

- **Shooter**: Fixed Front-Facing (`LAUNCHER_FORWARD_OFFSET_INCHES = -1.43995`, `shooterAngleOffsetRad = 0.0`).
- **Hood Servo**: `0.00` = **TOP** (95° launch angle), `0.40` = **BOTTOM** (60° launch angle).

---

## PS5 Controller Layout (Gamepad 1 Only)

- **Cross (X)**: Collect (`intakeTransfer.collect()`).
- **Square (□)**: Transfer (`intakeTransfer.transfer()`).
- **Circle (○)**: Repel (`intakeTransfer.repel()`).
- **R1 Bumper**: Feed slow & close gate.
- **L1 Bumper**: Stop intake/transfer, close gate & raise flower ramp.
- **D-Pad Left**: Open hood gate.
- **D-Pad Right / Options**: Reset alliance starting pose.
- **Automatic Hive Selection**: The HIVE (upper or lower cell) is automatically selected based on which half of the field the robot is on, using the alliance color selected in the separate Opmodes.
- **L2 Trigger**: Request gate/feed after 250 ms; feed is blocked if the selected CELL is on the opposite field half or the shot is invalid/over 85°.
- **R2 Trigger**: Hold to spin flywheel & **SOTM Auto-Aim** when the fire interlock is ready.
- **R3 (Right Stick Click)**: Live RPM Trim **+25 RPM**.
- **L3 (Left Stick Click)**: Live RPM Trim **-25 RPM**.

---

## 🛠️ Comprehensive Tuning Guide

### 1. Physical Launcher Offset
In `BioBuzzAllianceFireControlTeleOp.java`:
```java
private static final double LAUNCHER_FORWARD_OFFSET_INCHES = -1.43995; // 36.574625 mm behind robot center
private static final double LAUNCHER_LEFT_OFFSET_INCHES = 0.0;
```
- **How to tune**: Measure from the center of rotation of your drivetrain to the exit point of the shooter wheel using calipers or CAD. Accurate offsets ensure correct heading calculations while rotating.

---

### 2. Simulated Shot Table and Hood Mapping (`ShotLUT.java`)
The current table uses simulator RPM, launch angle, and recalculated flight-time values from 20–110 inches. Its current values range from 2953.53 to 4064.74 RPM; the shooter software limit is 4400 RPM. The `(8)` CSV attachment still matches this existing table; replace it when the requested centered CSV is available.

The simulator's launch angle maps linearly to the hood servo command using the CAD endpoints:
```java
double hoodServoPosition = ShotLUT.hoodPositionForLaunchAngle(launchAngleDeg);
```
- **95° (top of travel)** maps to servo `0.00`.
- **60° (bottom of travel)** maps to servo `0.40`.
- Angles between those endpoints interpolate linearly; values outside the range clamp to `0.00`–`0.40`.

---

### 3. Shoot-On-The-Move (SOTM) Motion & Latency
`BioBuzzFireControl` estimates field-relative velocity from consecutive Pedro Pathing poses. It predicts the virtual goal using launcher velocity and refines time of flight, range, RPM, and hood position for up to three passes each loop:

```text
virtualGoal = goal - launcherVelocity * (timeOfFlight + latency)
```

Tune `BioBuzzFireControl.LOOP_AND_FEEDER_LATENCY_SECONDS` in `BioBuzzFireControl.java`. It defaults to `0.32 s`, based on roughly 70 ms of loop/pipeline delay plus the 250 ms gate/feed delay.

- **Shots trail while driving or strafing**: Increase latency a little.
- **Shots lead the direction of travel**: Decrease latency a little.
- Test in both directions at a steady speed. If the result differs by direction, check odometry axes, signs, and velocity estimates before changing latency.
- Verify stationary shots first. The velocity estimate needs consecutive valid pose samples, and invalid/stale samples can briefly invalidate the solution.

The flywheel mechanism recalculates its RPM target each periodic loop. The active shot table, launcher offset, hood mapping, and latency all affect the result; tune one at a time. The fixed-front hood now receives the valid table servo position directly, with the legacy hood dip compensation bypassed during fire-control tracking. The flywheel uses kV = 0.000025 as a starting value and scales motor power by 12.6 V / measured voltage; voltage no longer shifts the RPM setpoint.

---

### 4. Live Driver RPM Trim (R3 / L3 Clicks)
To make adjustments during competition matches without stopping:
- Click **R3** (Right Stick Click) -> Adds **+25 RPM** trim.
- Click **L3** (Left Stick Click) -> Subtracts **-25 RPM** trim.
- The active trim is displayed live on Driver Station telemetry (`RPM Trim: +25 RPM`).

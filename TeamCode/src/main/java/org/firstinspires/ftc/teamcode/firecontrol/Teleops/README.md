# BioBuzz Alliance TeleOps with Fire Control SOTM

Official alliance TeleOp OpModes for FTC BioBuzz integrated with Shoot-On-The-Move (SOTM) **Fire Control**, designed for a **Single PS5 DualSense Controller (Driver 1)**.

## Included OpModes

- **`BioBuzzBlueFireControlTeleOp.java`**: Blue Alliance TeleOp (`"Blue Alliance FireControl TeleOp"`).
- **`BioBuzzRedFireControlTeleOp.java`**: Red Alliance TeleOp (`"Red Alliance FireControl TeleOp"`).
- **`BioBuzzAllianceFireControlTeleOp.java`**: Abstract base TeleOp with single-controller bindings and SOTM auto-aiming.
- **`BioBuzzFlywheelTuner.java`**: Interactive tuning OpMode (`"Fire Control Flywheel Distance Tuner"`) for multi-location field calibration, live $k_P$ adjustment, and automatic $m \cdot \text{distance} + b$ model fitting. See [FLYWHEEL_TUNER_README.md](FLYWHEEL_TUNER_README.md).

---

## Robot Configuration

- **Shooter**: Fixed Front-Facing (`LAUNCHER_FORWARD_OFFSET_INCHES = 8.0`, `shooterAngleOffsetRad = 0.0`).
- **Hood Servo**: `0.0` = **UP** (high arc, close shots at ~20"), `0.35` = **DOWN** (flat trajectory, long shots at ~120").

---

## PS5 Controller Layout (Gamepad 1 Only)

- **Cross (X)**: Collect (`intakeTransfer.collect()`).
- **Square (□)**: Transfer (`intakeTransfer.transfer()`).
- **Circle (○)**: Repel (`intakeTransfer.repel()`).
- **R1 Bumper**: Feed slow & close gate.
- **L1 Bumper**: Stop intake/transfer, close gate & raise flower ramp.
- **D-Pad Up**: Preset hood UP & raise flower ramp.
- **D-Pad Down**: Preset hood DOWN & lower flower ramp.
- **D-Pad Left**: Open hood gate.
- **D-Pad Right / Options**: Reset alliance starting pose.
- **L2 Trigger**: Open gate & timed feed (`250ms`).
- **R2 Trigger**: Hold to spin flywheel & **SOTM Auto-Aim**.
- **R3 (Right Stick Click)**: Live RPM Trim **+25 RPM**.
- **L3 (Left Stick Click)**: Live RPM Trim **-25 RPM**.

---

## 🛠️ Comprehensive Tuning Guide

### 1. Physical Launcher Offset
In `BioBuzzAllianceFireControlTeleOp.java`:
```java
private static final double LAUNCHER_FORWARD_OFFSET_INCHES = 8.0; // Distance forward from robot center
private static final double LAUNCHER_LEFT_OFFSET_INCHES = 0.0;
```
- **How to tune**: Measure from the center of rotation of your drivetrain to the exit point of the shooter wheel using calipers or CAD. Accurate offsets ensure correct heading calculations while rotating.

---

### 2. Distance vs. RPM Fit (`ShotLUT.java`)
In `ShotLUT.java`:
```java
double slope = 2.66667;
double intercept = 871.49;
```
- **Shots land short at all distances**: Raise `intercept` (e.g., `871.49` -> `900.0`).
- **Shots land high at all distances**: Lower `intercept` (e.g., `871.49` -> `840.0`).
- **Short shots score, but long shots drop short**: Increase `slope` (e.g., `2.66` -> `2.85`).

---

### 3. Hood Servo Position Bounds
In `ShotLUT.java`:
```java
double fraction = (distInches - 20.0) / (120.0 - 20.0);
double hoodServoPos = MathUtil.clamp(fraction * 0.35, 0.0, 0.35);
```
- **Close shots (20")**: Hood moves toward `0.0` (UP, steep vertical arc).
- **Far shots (120")**: Hood moves toward `0.35` (DOWN, flat straight trajectory).

---

### 4. Shoot-On-The-Move (SOTM) Motion & Latency
`BioBuzzFireControl` estimates field-relative velocity from consecutive Pedro Pathing poses. It predicts the virtual goal using launcher velocity and refines time of flight, range, RPM, and hood position for up to three passes each loop:

```text
virtualGoal = goal - launcherVelocity * (timeOfFlight + latency)
```

Tune `BioBuzzFireControl.LOOP_AND_FEEDER_LATENCY_SECONDS` in `BioBuzzFireControl.java`. It defaults to `0.32 s`, based on roughly 70 ms of loop/pipeline delay plus the 250 ms gate/feed delay.

- **Shots trail while driving or strafing**: Increase latency a little.
- **Shots lead the direction of travel**: Decrease latency a little.
- Test in both directions at a steady speed. If the result differs by direction, check odometry axes, signs, and velocity estimates before changing latency.
- Verify stationary shots first. The velocity estimate needs consecutive valid pose samples, and invalid/stale samples can briefly invalidate the solution.

The flywheel mechanism recalculates its RPM target each periodic loop. The active shot table, launcher offset, hood mapping, and latency all affect the result; tune one at a time.

---

### 5. Live Driver RPM Trim (R3 / L3 Clicks)
To make adjustments during competition matches without stopping:
- Click **R3** (Right Stick Click) -> Adds **+25 RPM** trim.
- Click **L3** (Left Stick Click) -> Subtracts **-25 RPM** trim.
- The active trim is displayed live on Driver Station telemetry (`RPM Trim: +25 RPM`).

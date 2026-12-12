# BioBuzz Alliance TeleOps with Fire Control SOTM

Official alliance TeleOp OpModes for FTC BioBuzz integrated with Shoot-On-The-Move (SOTM) **Fire Control**, designed for a **Single PS5 DualSense Controller (Driver 1)**.

## Included OpModes

- **`BioBuzzBlueFireControlTeleOp.java`**: Blue Alliance TeleOp (`"Blue Alliance FireControl TeleOp"`).
- **`BioBuzzRedFireControlTeleOp.java`**: Red Alliance TeleOp (`"Red Alliance FireControl TeleOp"`).
- **`BioBuzzAllianceFireControlTeleOp.java`**: Abstract base TeleOp with single-controller bindings and SOTM auto-aiming.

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
In `BioBuzzAllianceFireControlTeleOp.java` `setup()`:
```java
ShotCalculator.Config config = new ShotCalculator.Config();
config.phaseDelayMs = 30.0;    // Vision/Pose latency compensation (ms)
config.sotmDragCoeff = 0.006;  // Horizontal velocity drag decay
```
- **Strafing Drift (Lateral SOTM)**: Strafe side-to-side while firing. If shots lag behind travel direction, increase `phaseDelayMs` (e.g., to `45.0` ms).
- **Longitudinal Drag (Driving Away/Toward)**: Drive away from goal while firing. If shots land short, increase `sotmDragCoeff` (e.g., to `0.009`).

---

### 5. Live Driver RPM Trim (R3 / L3 Clicks)
To make adjustments during competition matches without stopping:
- Click **R3** (Right Stick Click) -> Adds **+25 RPM** trim.
- Click **L3** (Left Stick Click) -> Subtracts **-25 RPM** trim.
- The active trim is displayed live on Driver Station telemetry (`RPM Trim: +25 RPM`).

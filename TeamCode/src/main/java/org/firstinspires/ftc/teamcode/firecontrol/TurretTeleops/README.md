# BioBuzz Turret Alliance TeleOps with Fire Control SOTM

This folder contains the alliance TeleOp OpModes for FTC BioBuzz equipped with an **aiming turret** integrated with Shoot-On-The-Move (SOTM) **Fire Control**, designed for a **Single PS5 DualSense Controller (Driver 1)**.

## Included OpModes

- **`BioBuzzBlueTurretTeleOp.java`**: Blue Alliance Turret TeleOp (`"Blue Alliance Turret FireControl TeleOp"`).
- **`BioBuzzRedTurretTeleOp.java`**: Red Alliance Turret TeleOp (`"Red Alliance Turret FireControl TeleOp"`).
- **`BioBuzzAllianceTurretTeleOp.java`**: Abstract base TeleOp containing single-controller bindings, turret tracking updates, and SOTM auto-aiming logic.

---

## Robot Configuration

- **Shooter**: Turret-mounted Launcher (`BioBuzzTurret` active tracking).
- **Launcher Offsets**:
  - `LAUNCHER_FORWARD_OFFSET_INCHES = 0.0` (centered on turret).
  - `LAUNCHER_LEFT_OFFSET_INCHES = 0.0`.
- **Hood Servo Bounds**:
  - `0.0` = Hood **ALL THE WAY UP** (High arc for close-range shots at ~20").
  - `0.35` = Hood **ALL THE WAY DOWN** (Flat trajectory for long-distance shots at ~120").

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
- **R2 Trigger**: Hold to spin flywheel & enable **Turret SOTM Tracking**.
- **R3 (Right Stick Click)**: Live RPM Trim **+25 RPM**.
- **L3 (Left Stick Click)**: Live RPM Trim **-25 RPM**.

---

## 🛠️ Comprehensive Tuning Guide

### 1. Turret Gains (`BioBuzzTurret.java`)
Tune controller gains in this order:
1. **`kS`**: Minimum power to overcome static friction (~`0.04`).
2. **`kV`**: Feedforward power per deg/s velocity (~`0.0012`).
3. **`kVP`**: Proportional velocity error gain (~`0.001`).

### 2. Turret Latency (`LATENCY_S`)
- If the turret lags behind the target while spinning or driving, increase `LATENCY_S` (e.g., `0.07` to `0.09` seconds).

### 3. Distance vs. RPM Fit (`ShotLUT.java`)
In `ShotLUT.java`:
```java
double slope = 2.66667;
double intercept = 871.49;
```
- **Shots land short at all distances**: Raise `intercept` (e.g., `871.49` -> `900.0`).
- **Shots land high at all distances**: Lower `intercept` (e.g., `871.49` -> `840.0`).
- **Short shots score, but long shots drop short**: Increase `slope` (e.g., `2.66` -> `2.85`).

### 4. Hood Servo Position Bounds
In `ShotLUT.java`:
```java
double fraction = (distInches - 20.0) / (120.0 - 20.0);
double hoodServoPos = MathUtil.clamp(fraction * 0.35, 0.0, 0.35);
```
- **Close shots (20")**: Hood moves toward `0.0` (UP, steep vertical arc).
- **Far shots (120")**: Hood moves toward `0.35` (DOWN, flat straight trajectory).

### 5. Shoot-On-The-Move (SOTM) Motion & Latency
In `BioBuzzAllianceTurretTeleOp.java` `setup()`:
```java
ShotCalculator.Config config = new ShotCalculator.Config();
config.phaseDelayMs = 30.0;    // Vision/Pose latency compensation (ms)
config.sotmDragCoeff = 0.006;  // Horizontal velocity drag decay
```
- **Strafing Drift (Lateral SOTM)**: Strafe side-to-side while firing. If shots lag behind travel direction, increase `phaseDelayMs` (e.g., to `45.0` ms).
- **Longitudinal Drag (Driving Away/Toward)**: Drive away from goal while firing. If shots land short, increase `sotmDragCoeff` (e.g., to `0.009`).

### 6. Live Driver RPM Trim (R3 / L3 Clicks)
To make adjustments during competition matches without stopping:
- Click **R3** (Right Stick Click) -> Adds **+25 RPM** trim.
- Click **L3** (Left Stick Click) -> Subtracts **-25 RPM** trim.
- The active trim is displayed live on Driver Station telemetry (`RPM Trim: +25 RPM`, `Turret Angle: XX.X deg`).

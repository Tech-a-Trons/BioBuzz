# BioBuzz Turret Alliance TeleOps with Fire Control SOTM

This folder contains the alliance TeleOp OpModes for FTC BioBuzz equipped with an **aiming turret** integrated with Shoot-On-The-Move (SOTM) **Fire Control**, designed for a **Single PS5 DualSense Controller (Driver 1)**.

## Included OpModes

- **`BioBuzzBlueTurretTeleOp.java`**: Blue Alliance Turret TeleOp (`"Blue Alliance Turret FireControl TeleOp"`).
- **`BioBuzzRedTurretTeleOp.java`**: Red Alliance Turret TeleOp (`"Red Alliance Turret FireControl TeleOp"`).
- **`BioBuzzAllianceTurretTeleOp.java`**: Abstract base TeleOp containing single-controller bindings, turret tracking updates, and SOTM auto-aiming logic.
- **`BioBuzzTurretServoTuner.java`**: Fire Control utility OpMode for tuning both turret servos together and recording commanded positions for `BioBuzzTurret`.

---

## Robot Configuration

- **Turret actuators**: Two servos configured as `turretleft` and `turretright` (aliases `turret1` and `turret2` are also accepted). Both receive the same position command.
- **Shooter**: Turret-mounted launcher (`BioBuzzTurret` active tracking).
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

### 1. Turret Servo Calibration and Tracking (`BioBuzzTurret.java`)
Run **Fire Control Turret Servo Tuner** to move both turret servos together. D-pad up/down changes the command by `0.05`; right/left changes it by `0.01`; Y sets `0.05`, and A sets `1.00`. Record the command at the measured turret angles and update the `SERVO_LUT` entries in `BioBuzzTurret.java`.

The current lookup has calibration points at `-90`, `-45`, `0`, `+45`, and `+90` degrees. Adjust `MIN_DEG` / `MAX_DEG` to the real safe travel range and `TURRET_SIGN` if the commanded direction is reversed. Both servos receive the same interpolated position.

The outer `P`, `I`, and `D` controller tracks the desired turret angle, while `ffRate` anticipates translation and robot rotation. Begin with `I = 0`, tune `P` for responsive tracking, and add only enough `D` to reduce overshoot. If chassis rotation causes aim to lag, check the feedforward sign and `VEL_ALPHA` / `OMEGA_ALPHA` filtering before changing the PID gains. Tune servo endpoints with the mechanism clear of obstructions.

### 2. Shared Loop and Feeder Latency
Tune `BioBuzzFireControl.LOOP_AND_FEEDER_LATENCY_SECONDS` in `BioBuzzFireControl.java`; it is shared by virtual-goal prediction and turret pose projection. The default `0.32 s` estimates about 70 ms of loop/pipeline delay plus the 250 ms gate/feed delay.

- If shots or turret aim trail during steady translation, increase the value slightly; if they lead, decrease it.
- Test forward, reverse, and strafing motion. Asymmetric errors usually point to odometry axis/sign or launcher-offset issues.
- Avoid tuning turret PID and latency at the same time. First establish stable stationary tracking, then calibrate latency while moving.

Fire control uses live odometry to lead the goal by launcher velocity times time of flight plus latency, and refines the shot distance, RPM, and hood in at most three passes per loop. The flywheel mechanism updates RPM each periodic loop.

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

### 5. Shot-On-The-Move (SOTM) Refinement
Each loop, fire control uses Pedro pose history to estimate field velocity and predicts a virtual goal using launcher velocity, time of flight, and the shared loop/feed latency. It refines distance, time of flight, RPM, and hood for up to three passes. The turret then tracks the predicted heading while its angular feedforward counters chassis rotation.

For latency tuning steps and troubleshooting motion-direction errors, use the shared `BioBuzzFireControl.LOOP_AND_FEEDER_LATENCY_SECONDS` setting described above. Keep this separate from shot-table and turret PID tuning.

### 6. Live Driver RPM Trim (R3 / L3 Clicks)
To make adjustments during competition matches without stopping:
- Click **R3** (Right Stick Click) -> Adds **+25 RPM** trim.
- Click **L3** (Left Stick Click) -> Subtracts **-25 RPM** trim.
- The active trim is displayed live on Driver Station telemetry (`RPM Trim: +25 RPM`, `Turret Angle: XX.X deg`).

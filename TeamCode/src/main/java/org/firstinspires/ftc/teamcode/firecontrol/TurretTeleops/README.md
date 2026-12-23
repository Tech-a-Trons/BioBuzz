# BioBuzz Turret Alliance TeleOps with Fire Control SOTM

For the full system and tuning guide, see the [firecontrol folder README](../README.md).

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
  - `LAUNCHER_FORWARD_OFFSET_INCHES = -1.43995` (-36.574625 mm behind robot center).
  - `LAUNCHER_LEFT_OFFSET_INCHES = 0.0`.
- **Hood Servo Bounds**:
  - `0.00` = hood at the **TOP** of travel (95° launch angle).
  - `0.40` = hood at the **BOTTOM** of travel (60° launch angle).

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
- **R2 Trigger**: Hold to spin flywheel and enable **Turret SOTM Tracking** when the fire interlock is ready.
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

### 3. Simulated Shot Table and Hood Mapping (`ShotLUT.java`)
The current table uses simulator RPM, launch angle, and recalculated flight-time values from 20–110 inches. Its current values range from 2953.53 to 4064.74 RPM; the shooter software limit is 4400 RPM. The `(8)` CSV attachment still matches this existing table; replace it when the requested centered CSV is available.

The simulator's launch angle maps linearly to the hood servo command using the CAD endpoints:
```java
double hoodServoPosition = ShotLUT.hoodPositionForLaunchAngle(launchAngleDeg);
```
- **95° (top of travel)** maps to servo `0.00`.
- **60° (bottom of travel)** maps to servo `0.40`.
- Angles between those endpoints interpolate linearly; values outside the range clamp to `0.00`–`0.40`.


### 4. Shot-On-The-Move (SOTM) Refinement
Each loop, fire control uses Pedro pose history to estimate field velocity and predicts a virtual goal using launcher velocity, time of flight, and the shared loop/feed latency. It refines distance, time of flight, RPM, and hood for up to three passes. The turret then tracks the predicted heading while its angular feedforward counters chassis rotation.

For latency tuning steps and troubleshooting motion-direction errors, use the shared `BioBuzzFireControl.LOOP_AND_FEEDER_LATENCY_SECONDS` setting described above. Keep this separate from shot-table and turret PID tuning.

### 5. Live Driver RPM Trim (R3 / L3 Clicks)
To make adjustments during competition matches without stopping:
- Click **R3** (Right Stick Click) -> Adds **+25 RPM** trim.
- Click **L3** (Left Stick Click) -> Subtracts **-25 RPM** trim.
- The active trim is displayed live on Driver Station telemetry (`RPM Trim: +25 RPM`, `Turret Angle: XX.X deg`).

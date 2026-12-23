# BioBuzz Flywheel Tuner Guide

This guide explains how to use **`BioBuzzFlywheelTuner.java`** (`"Fire Control Flywheel Distance Tuner"`). For the full system overview, dynamic movement explanation, hood/turret tuning, and current caveats, see the [firecontrol folder guide](../README.md).

Use Pedro Pathing to drive while tuning the flywheel's manual RPM target and kP gain. The tuner applies that target directly, updates the shooter in its loop, and calculates a linear distance-to-RPM fit from two saved points. You can also [open the browser Pollen simulator](../BioBuzzPollenSimulator.html) for physics-based RPM and hood-angle estimates.

---

## Gamepad 1 Controls

Press **Start (Options)** or **Touchpad** to toggle between **TUNER** mode (default) and **TELEOP** mode.

### Always Active (Both Modes)

| Button / Control | Function | Description |
| --- | --- | --- |
| **Left Stick Y / X** | Drive Robot | Move and strafe across the field. |
| **Right Stick X** | Rotate Robot | Turn the robot left or right. |
| **Right Stick Y** | Move Hood (Manual) | Continuously adjusts hood between `0.00` (up / steeper) and `0.40` (down / flatter); switches hood to `MANUAL`. |
| **Right Trigger (R2)** | Spin Flywheel | Hold to run outtake motors at target RPM. |
| **Left Trigger (L2)** | Feed Sample | Opens gate, waits 250 ms, then feeds (blocked on opposite field half). Holds to feed in TUNER mode; latches in TELEOP mode. |
| **R3 / L3 (Stick Clicks)** | Live RPM Trim | Adjust requested RPM by +/- 25 RPM. |
| **Start (Options) / Touchpad** | Mode Toggle | Switch between TUNER and TELEOP control modes. |

### TUNER Mode (Default)

| Button / Control | Function | Description |
| --- | --- | --- |
| **D-Pad Up / Down** | Coarse RPM Adjust | Adjust requested RPM by +/- 25 RPM. |
| **D-Pad Right / Left** | Fine RPM Adjust | Adjust requested RPM by +/- 5 RPM. |
| **R1 / L1 Bumpers** | Live kP Adjust | Adjust kP feedback gain by +/- 0.000005. |
| **Cross (A)** | Save Point 1 (Near) | Record near field coordinates, distance, RPM, and hood position. |
| **Circle (B)** | Save Point 2 (Far) | Record far field coordinates, distance, RPM, and hood position. |
| **Square (X)** | Clear Points | Reset recorded calibration points. |
| **Triangle (Y)** | Reset RPM | Reset target RPM to default (1350 RPM). |
| **Back** | Hood AUTO / MANUAL | Toggle hood between automatic `ShotLUT` tracking and manual control. |

### TELEOP Mode (Matches `BioBuzzAllianceFireControlTeleOp`)

| Button / Control | Function | Description |
| --- | --- | --- |
| **Cross (A)** | Collect | Run intake and transfer to collect (`intake=1, transfer=1`) and cancel pending feed. |
| **Square (X)** | Transfer | Run transfer only (`intake=0, transfer=-1`). |
| **Circle (B)** | Repel | Reverse intake and transfer (`intake=-1, transfer=1`). |
| **Triangle (Y)** | Toggle/Confirm CELL | Toggle/confirm upward CELL selection (`goalSelector.toggleUpperCellUp()`). |
| **D-Pad Up / Down** | Hood Step (Manual) | Step hood position by `±0.01` (`MANUAL` mode). |
| **R1 Bumper** | Feed Slow | Run slow feed (`intake=1, transfer=-0.8`) and close gate. |
| **L1 Bumper** | Stop & Close Gate | Stop intake/transfer, close gate, and cancel pending feed. |
| **D-Pad Left** | Open Gate | Open the hood gate (`0.0`). |
| **D-Pad Right / Back** | Reset Pose | Reset Pedro pose to the alliance starting pose. |

The hood servo tracks `ShotLUT` automatically in `AUTO` mode whenever launcher-to-goal distance is within 20–110 inches, and stays within `0.00–0.40` in `MANUAL` mode.

---

## Field Tuning Procedure

### Step 1: Calibrate Point 1 (Near Distance)
1. Initialize **`Fire Control Flywheel Distance Tuner`** on the Driver Station.
2. Drive the robot to a near shooting position using the joysticks.
3. Hold **Right Trigger (R2)** to spin up the flywheel.
4. Use the D-Pad to adjust RPM until test samples hit the target center.
5. Hold **Left Trigger (L2)** to feed test samples into the launcher.
6. Adjust kP using **R1/L1 Bumpers** if RPM sags during launch.
7. Press **Cross (A)** to record Point 1.

### Step 2: Calibrate Point 2 (Far Distance)
1. Drive the robot to a far shooting position.
2. Hold **Right Trigger (R2)** to spin up the flywheel.
3. Adjust RPM until test samples score consistently at distance.
4. Press **Circle (B)** to record Point 2.

### Step 3: Apply Derived Linear Model
Telemetry displays the calculated linear model:

slope = (RPM2 - RPM1) / (Distance2 - Distance1)
intercept = RPM1 - (slope * Distance1)

```text
=== CALCULATED SHOT FIT ===
Formula: RPM = SLOPE * dist + INTERCEPT
ShotLUT.java slope: SLOPE
ShotLUT.java intercept: INTERCEPT
```

The live two-point fit is a field-tuning estimate. The active shot table currently uses the per-distance physics results stored in `ShotLUT.createBioBuzzDefaultTable()`, spanning 20–110 inches with targets from 2953.53 to 4064.74 RPM. The shooter target is limited in code to 850–4400 RPM.

---

## Telemetry Reference

Telemetry displays real-time data while driving and tuning:

- **Current Pose**: Live Pedro Pathing coordinates (X, Y, Heading).
- **Launcher distance from goal**: Distance from the calculated launcher exit point to the active goal, in inches.
- **Simulator lookup**: Interpolated RPM and hood servo target for launcher distances from 20 to 110 inches.
- **Requested RPM**: Manual base RPM selected with the D-pad (clamped to 850–4400 RPM).
- **Target RPM**: Effective setpoint sent to the velocity controller after safety limits. Battery voltage does not alter the target RPM.
- **Current RPM**: Measured encoder speed in RPM.
- **RPM Error**: Target RPM minus current RPM.
- **Active kP**: Live proportional feedback gain.
- **Motor Power**: Outtake motor power (0.00 to 1.00), scaled for measured battery voltage.
- **Battery Voltage**: Real-time battery voltage.
- **Active kV**: Feedforward power per target degree/second; default is 0.000025 and should be retuned from measured RPM response.
- **Saved Point 1**: Near coordinates, distance, and RPM.
- **Saved Point 2**: Far coordinates, distance, and RPM.

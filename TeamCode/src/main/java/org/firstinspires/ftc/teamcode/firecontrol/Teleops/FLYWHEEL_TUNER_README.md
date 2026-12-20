# BioBuzz Flywheel Tuner Guide

This guide explains how to use **`BioBuzzFlywheelTuner.java`** (`"Fire Control Flywheel Distance Tuner"`).
Use Pedro Pathing to drive while tuning the flywheel's manual RPM target and kP gain. The tuner applies that target directly, updates the shooter in its loop, and calculates a linear distance-to-RPM fit from two saved points.

---

## Gamepad 1 Controls

| Button / Control | Function | Description |
| --- | --- | --- |
| **Left Stick Y / X** | Drive Robot | Move and strafe across the field. |
| **Right Stick X** | Rotate Robot | Turn the robot left or right. |
| **Right Trigger (R2)** | Spin Flywheel | Run outtake motors at target RPM. |
| **Left Trigger (L2)** | Shoot Test Sample | Open gate and run intake/transfer feed. |
| **D-Pad Up / Down** | Coarse RPM Adjust | Adjust requested RPM by +/- 25 RPM. |
| **D-Pad Right / Left** | Fine RPM Adjust | Adjust requested RPM by +/- 5 RPM. |
| **R1 / L1 Bumpers** | Live kP Adjust | Adjust kP feedback gain by +/- 0.000005. |
| **Cross (A)** | Save Point 1 (Near) | Record near field coordinates, distance, and RPM. |
| **Circle (B)** | Save Point 2 (Far) | Record far field coordinates, distance, and RPM. |
| **Square (X)** | Clear Points | Reset recorded calibration points. |
| **Triangle (Y)** | Reset RPM | Reset target RPM to default (1350 RPM). |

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

Copy the displayed numeric values into `slope` and `intercept` inside `ShotLUT.createBioBuzzDefaultTable()` in `ShotLUT.java`. The table caps values to the shooter's 850–1550 RPM safety range.

```java
double slope = 2.66667; // Replace with the displayed slope
double intercept = 871.49; // Replace with the displayed intercept
```

---

## Telemetry Reference

Telemetry displays real-time data while driving and tuning:

- **Current Pose**: Live Pedro Pathing coordinates (X, Y, Heading).
- **Distance to Goal**: Distance from current pose to active goal in inches.
- **Requested RPM**: Manual base RPM selected with the D-pad (clamped to 850–1550 RPM).
- **Target RPM (voltage compensated)**: Effective setpoint sent to the velocity controller after battery compensation and safety limits.
- **Current RPM**: Measured encoder speed in RPM.
- **RPM Error**: Voltage-compensated target RPM minus current RPM.
- **Active kP**: Live proportional feedback gain.
- **Motor Power**: Outtake motor power (0.00 to 1.00).
- **Battery Voltage**: Real-time battery voltage.
- **Saved Point 1**: Near coordinates, distance, and RPM.
- **Saved Point 2**: Far coordinates, distance, and RPM.

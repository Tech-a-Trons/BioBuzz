# TeamCode Source Guide

TeamCode contains the robot code for BioBuzz. FTC discovers enabled OpModes from their annotations, so keep competition OpModes in the source set and preserve their `@TeleOp` / `@Autonomous` annotations.

## Source layout

```text
org/firstinspires/ftc/teamcode/
├── Personal/                 Individual experiments and practice OpModes
│   ├── Aarush/
│   ├── Niranjan/
│   └── Pranav/
└── Season/                   Current-season robot code
    ├── Auto/                 Autonomous OpModes and Pedro Pathing setup
    │   └── pedro/            Pathing constants, tuning, and procedures
    ├── Prototypes/           Experimental robot and mechanism code
    ├── SensorStuff/          Sensor examples, diagnostics, and calibration
    ├── Subsystems/           Reusable mechanisms and robot composition
    │   └── TuffBot/
    │       ├── Robot/        Robot-level wiring (ProtoBot)
    │       └── Subsystems/
    │           ├── comp1/    Current competition mechanisms
    │           └── preseason/ Earlier mechanism implementations
    └── TeleOp/               Competition TeleOp, tuners, and pose storage
```

## Where to put new code

- Put an enabled competition OpMode in `Season/Auto` or `Season/TeleOp`.
- Put reusable hardware behavior in `Season/Subsystems/TuffBot/Subsystems`, grouped by robot or season/version.
- Put calibration and hardware diagnostics in `Season/SensorStuff`.
- Keep personal practice code under the matching `Personal/<name>` package.
- Keep experiments that are not part of the active robot under `Season/Prototypes`.

Use matching Java package declarations when creating files in a directory. Prefer descriptive class and file names, and avoid duplicate class names in the same package.

## Active robot wiring

`Season/Subsystems/TuffBot/Robot/ProtoBot.java` composes the robot mechanisms. The current competition mechanisms are in `Season/Subsystems/TuffBot/Subsystems/comp1`; `preseason` contains earlier versions. Autonomous and TeleOp OpModes initialize the robot through this composition.

The FTC SDK samples live separately in the `FtcRobotController` module. Keep team robot code in `TeamCode`.

## Current comp1 flywheel and hood tuning

These values describe the current competition mechanisms under `Season/Subsystems/TuffBot/Subsystems/comp1` and are separate from the `firecontrol` package's shot-table hood positions.

- **Flywheel motor direction:** `FlywheelShooter.LEFT_SIGN = 1` and `RIGHT_SIGN = -1`. The signs are intentionally opposite for the installed motor orientations. If one wheel fights the other, verify the motor wiring and direction on blocks before changing these constants.
- **Hood presets:** `HoodGate.HOOD_UP = 0.29` and `HOOD_DOWN = 0.34`. In this mechanism, the UP preset has the lower servo position. These are calibrated preset positions, not the firecontrol shot-table's `0.0`–`0.35` hood mapping.
- **Hood velocity compensation:** `HoodGate` shifts from the selected preset based on flywheel speed dip. Tune `HOOD_COMP_GAIN`, `HOOD_COMP_MAX`, and the smoothing time constants only after confirming the flywheel RPM reading and stationary hood presets. Check the linkage’s safe travel before increasing compensation limits.

When changing these calibrations, update this guide and verify the mechanism at low power before feeding game pieces.

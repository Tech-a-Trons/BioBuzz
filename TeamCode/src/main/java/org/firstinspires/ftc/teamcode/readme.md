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

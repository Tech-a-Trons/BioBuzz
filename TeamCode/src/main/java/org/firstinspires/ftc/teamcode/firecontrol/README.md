# FTC BioBuzz Fire Control

FTC adaptation of Shoot-On-The-Move (SOTM) fire control for BioBuzz, adapted from `frc-fire-control` with zero WPILib dependencies.

## What's included

- **`ShotCalculator`**: Newton-method SOTM solver. Computes required RPM, flight time, and auto-aim heading.
- **`ProjectileSimulator`**: RK4 projectile simulation with drag and Magnus lift.
- **`ShotLUT` & `ShotParameters`**: Distance-keyed lookup table binding RPM, hood position (`0.0` UP to `0.35` DOWN), and TOF.
- **`FuelPhysicsSim`**: 3D game element physics simulator for FTC field scoring.
- **`BioBuzzFireControl`**: FTC bridge linking Pedro Pathing `Pose` to the solver.
- **`Teleops/`**: Alliance TeleOps (`BioBuzzBlueFireControlTeleOp.java`, `BioBuzzRedFireControlTeleOp.java`) configured for a **Single PS5 DualSense Controller**.

## Quick Start

```java
BioBuzzFireControl fireControl = new BioBuzzFireControl();

BioBuzzFireControl.Solution solution = fireControl.calculate(
    follower.getPose(), dtSeconds, goalXInches, goalYInches, 8.0, 0.0
);

if (solution.isValid()) {
    double targetRpm = solution.rpm();
    double aimHeading = solution.fieldHeadingRadians();
    double hoodPos = solution.hoodPosition(); // 0.0 (UP) .. 0.35 (DOWN)
}
```

## License

MIT License. FTC BioBuzz / FRC Team 5962 perSEVERE.

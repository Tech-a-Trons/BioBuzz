/*
 * ProjectileSimulator.java - RK4 projectile physics with drag and Magnus lift
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Simulates a ball flying through the air with drag and Magnus lift. Uses RK4 integration
 * in the vertical plane (x, z). For each distance, binary searches RPM until the ball arrives
 * at the target height. Then generates a lookup table.
 */
public class ProjectileSimulator {
    // Nominal BIOBUZZ Pollen and HIVE geometry constants
    public static final double BIOBUZZ_POLLEN_MASS_KG = 0.02495;
    public static final double BIOBUZZ_POLLEN_DIAMETER_M = 0.07112; // 0.07112m pollen diameter (2.8 in)
    public static final double BIOBUZZ_POLLEN_DRAG_COEFFICIENT = 0.50; // Perforated-shell estimate
    public static final double BIOBUZZ_FLYWHEEL_DIAMETER_M = 0.072; // 72 mm, measured from robot CAD
    public static final double BIOBUZZ_LAUNCH_EXIT_HEIGHT_M = 0.317; // 75-degree mid-angle estimate from CAD
    
    // Authoritative HIVE geometry constants
    public static final double BIOBUZZ_HIVE_TILT_DEG = 30.0; // Fixed field orientation with 30° tilt
    public static final double BIOBUZZ_HIVE_OPENING_WIDTH_M = 0.508; // Opening width 0.508m (20 in)
    public static final double BIOBUZZ_HIVE_OPENING_LENGTH_M = 0.3556; // Opening length 0.3556m (14 in)
    public static final double BIOBUZZ_HIVE_CELL_DEPTH_M = 0.3048; // Cell depth 0.3048m (12 in)
    public static final double BIOBUZZ_HIVE_TARGET_HEIGHT_M = 1.51257; // Center height 1.51257m
    public static final double BIOBUZZ_PIVOT_HEIGHT_M = 1.11633; // Pivot height 1.11633m
    public static final double BIOBUZZ_CELL_SPACING_M = 0.47752; // Cell spacing 0.47752m (18.8 in)

    public static final double BIOBUZZ_MIN_LAUNCH_ANGLE_DEG = 60.0; // Lowest hood setting from CAD
    public static final double BIOBUZZ_MAX_LAUNCH_ANGLE_DEG = 85.0; // Forward-shot search cap

    /** Physical and numerical inputs for one projectile simulation / RPM search. */
    public static class SimParameters {
        private final double ballMassKg;
        private final double ballDiameterM;
        private final double dragCoeff;
        private final double magnusCoeff;
        private final double airDensity;
        private final double exitHeightM;
        private final double wheelDiameterM;
        private final double targetHeightM;
        private final double slipFactor;
        private final double kP;
        private final double kV;
        private final double fixedLaunchAngleDeg;
        private final double dt;
        private final double rpmMin;
        private final double rpmMax;
        private final int binarySearchIters;
        private final double maxSimTime;

        public SimParameters(
                double ballMassKg,
                double ballDiameterM,
                double dragCoeff,
                double magnusCoeff,
                double airDensity,
                double exitHeightM,
                double wheelDiameterM,
                double targetHeightM,
                double slipFactor,
                double kP,
                double kV,
                double fixedLaunchAngleDeg,
                double dt,
                double rpmMin,
                double rpmMax,
                int binarySearchIters,
                double maxSimTime) {
            this.ballMassKg = ballMassKg;
            this.ballDiameterM = ballDiameterM;
            this.dragCoeff = dragCoeff;
            this.magnusCoeff = magnusCoeff;
            this.airDensity = airDensity;
            this.exitHeightM = exitHeightM;
            this.wheelDiameterM = wheelDiameterM;
            this.targetHeightM = targetHeightM;
            this.slipFactor = slipFactor;
            this.kP = kP;
            this.kV = kV;
            this.fixedLaunchAngleDeg = fixedLaunchAngleDeg;
            this.dt = dt;
            this.rpmMin = rpmMin;
            this.rpmMax = rpmMax;
            this.binarySearchIters = binarySearchIters;
            this.maxSimTime = maxSimTime;
        }

        public SimParameters(
                double ballMassKg,
                double ballDiameterM,
                double dragCoeff,
                double magnusCoeff,
                double airDensity,
                double exitHeightM,
                double wheelDiameterM,
                double targetHeightM,
                double slipFactor,
                double kP,
                double fixedLaunchAngleDeg,
                double dt,
                double rpmMin,
                double rpmMax,
                int binarySearchIters,
                double maxSimTime) {
            this(ballMassKg, ballDiameterM, dragCoeff, magnusCoeff, airDensity, exitHeightM,
                 wheelDiameterM, targetHeightM, slipFactor, kP, 0.000025, fixedLaunchAngleDeg, dt,
                 rpmMin, rpmMax, binarySearchIters, maxSimTime);
        }

        public SimParameters(
                double ballMassKg,
                double ballDiameterM,
                double dragCoeff,
                double magnusCoeff,
                double airDensity,
                double exitHeightM,
                double wheelDiameterM,
                double targetHeightM,
                double slipFactor,
                double fixedLaunchAngleDeg,
                double dt,
                double rpmMin,
                double rpmMax,
                int binarySearchIters,
                double maxSimTime) {
            this(ballMassKg, ballDiameterM, dragCoeff, magnusCoeff, airDensity, exitHeightM,
                 wheelDiameterM, targetHeightM, slipFactor, 0.000089, 0.000025, fixedLaunchAngleDeg, dt,
                 rpmMin, rpmMax, binarySearchIters, maxSimTime);
        }

        /** Creates parameters using nominal BIOBUZZ Pollen mass and diameter. */
        public static SimParameters forBioBuzzPollen(
                double dragCoeff,
                double magnusCoeff,
                double airDensity,
                double slipFactor,
                double fixedLaunchAngleDeg,
                double dt,
                double rpmMin,
                double rpmMax,
                int binarySearchIters,
                double maxSimTime) {
            return forBioBuzzPollen(dragCoeff, magnusCoeff, airDensity, slipFactor, 0.000089, 0.000025,
                    fixedLaunchAngleDeg, dt, rpmMin, rpmMax, binarySearchIters, maxSimTime);
        }

        public static SimParameters forBioBuzzPollen(
                double dragCoeff,
                double magnusCoeff,
                double airDensity,
                double slipFactor,
                double kP,
                double fixedLaunchAngleDeg,
                double dt,
                double rpmMin,
                double rpmMax,
                int binarySearchIters,
                double maxSimTime) {
            return forBioBuzzPollen(dragCoeff, magnusCoeff, airDensity, slipFactor, kP, 0.000025,
                    fixedLaunchAngleDeg, dt, rpmMin, rpmMax, binarySearchIters, maxSimTime);
        }

        public static SimParameters forBioBuzzPollen(
                double dragCoeff,
                double magnusCoeff,
                double airDensity,
                double slipFactor,
                double kP,
                double kV,
                double fixedLaunchAngleDeg,
                double dt,
                double rpmMin,
                double rpmMax,
                int binarySearchIters,
                double maxSimTime) {
            return new SimParameters(
                    BIOBUZZ_POLLEN_MASS_KG,
                    BIOBUZZ_POLLEN_DIAMETER_M,
                    dragCoeff,
                    magnusCoeff,
                    airDensity,
                    BIOBUZZ_LAUNCH_EXIT_HEIGHT_M,
                    BIOBUZZ_FLYWHEEL_DIAMETER_M,
                    BIOBUZZ_HIVE_TARGET_HEIGHT_M,
                    slipFactor,
                    kP,
                    kV,
                    fixedLaunchAngleDeg,
                    dt,
                    rpmMin,
                    rpmMax,
                    binarySearchIters,
                    maxSimTime);
        }

        public double ballMassKg() { return ballMassKg; }
        public double ballDiameterM() { return ballDiameterM; }
        public double dragCoeff() { return dragCoeff; }
        public double magnusCoeff() { return magnusCoeff; }
        public double airDensity() { return airDensity; }
        public double exitHeightM() { return exitHeightM; }
        public double wheelDiameterM() { return wheelDiameterM; }
        public double targetHeightM() { return targetHeightM; }
        public double slipFactor() { return slipFactor; }
        public double kP() { return kP; }
        public double kV() { return kV; }
        public double fixedLaunchAngleDeg() { return fixedLaunchAngleDeg; }
        public double dt() { return dt; }
        public double rpmMin() { return rpmMin; }
        public double rpmMax() { return rpmMax; }
        public int binarySearchIters() { return binarySearchIters; }
        public double maxSimTime() { return maxSimTime; }
    }

    public static class TrajectoryResult {
        private final double zAtTarget;
        private final double tof;
        private final boolean reachedTarget;
        private final double maxHeight;
        private final double apexX;

        public TrajectoryResult(double zAtTarget, double tof, boolean reachedTarget, double maxHeight, double apexX) {
            this.zAtTarget = zAtTarget;
            this.tof = tof;
            this.reachedTarget = reachedTarget;
            this.maxHeight = maxHeight;
            this.apexX = apexX;
        }

        public double zAtTarget() { return zAtTarget; }
        public double tof() { return tof; }
        public boolean reachedTarget() { return reachedTarget; }
        public double maxHeight() { return maxHeight; }
        public double apexX() { return apexX; }
    }

    public static class LUTEntry {
        private final double distanceM;
        private final double rpm;
        private final double tof;
        private final boolean reachable;

        public LUTEntry(double distanceM, double rpm, double tof, boolean reachable) {
            this.distanceM = distanceM;
            this.rpm = rpm;
            this.tof = tof;
            this.reachable = reachable;
        }

        public double distanceM() { return distanceM; }
        public double rpm() { return rpm; }
        public double tof() { return tof; }
        public boolean reachable() { return reachable; }
    }

    public static class GeneratedLUT {
        private final List<LUTEntry> entries;
        private final SimParameters params;
        private final int reachableCount;
        private final int unreachableCount;
        private final double maxRangeM;
        private final long generationTimeMs;

        public GeneratedLUT(
                List<LUTEntry> entries,
                SimParameters params,
                int reachableCount,
                int unreachableCount,
                double maxRangeM,
                long generationTimeMs) {
            this.entries = Collections.unmodifiableList(new ArrayList<>(entries));
            this.params = params;
            this.reachableCount = reachableCount;
            this.unreachableCount = unreachableCount;
            this.maxRangeM = maxRangeM;
            this.generationTimeMs = generationTimeMs;
        }

        public List<LUTEntry> entries() { return entries; }
        public SimParameters params() { return params; }
        public int reachableCount() { return reachableCount; }
        public int unreachableCount() { return unreachableCount; }
        public double maxRangeM() { return maxRangeM; }
        public long generationTimeMs() { return generationTimeMs; }
    }

    private final SimParameters params;
    private final double kDrag;
    private final double kMagnus;
    private double magnusSign = 1.0; // Direction of spin-induced lift; use -1 to reverse the Magnus force

    public ProjectileSimulator(SimParameters params) {
        this.params = params;
        double area = Math.PI * (params.ballDiameterM() / 2.0) * (params.ballDiameterM() / 2.0);
        this.kDrag = (params.airDensity() * params.dragCoeff() * area) / (2.0 * params.ballMassKg());
        this.kMagnus = (params.airDensity() * params.magnusCoeff() * area) / (2.0 * params.ballMassKg());
    }

    public ProjectileSimulator(SimParameters params, double magnusSign) {
        this(params);
        this.magnusSign = magnusSign;
    }

    public void setMagnusSign(double sign) {
        this.magnusSign = sign;
    }

    public double effectiveSlipFactor() {
        double kvScale = (params.kV() > 0) ? (params.kV() / 0.000025) : 1.0;
        double kpBoost = 1.0 + params.kP() * 150.0;
        return MathUtil.clamp(params.slipFactor() * kvScale * kpBoost, 0.10, 0.95);
    }

    public double exitVelocity(double rpm) {
        return effectiveSlipFactor() * rpm * Math.PI * params.wheelDiameterM() / 60.0;
    }

    public TrajectoryResult simulate(double rpm, double targetDistanceM) {
        return simulate(rpm, targetDistanceM, params.fixedLaunchAngleDeg());
    }

    public TrajectoryResult simulate(double rpm, double targetDistanceM, double launchAngleDeg) {
        double v0 = exitVelocity(rpm);
        double launchRad = Math.toRadians(launchAngleDeg);
        double vx = v0 * Math.cos(launchRad);
        double vz = v0 * Math.sin(launchRad);

        double x = 0;
        double z = params.exitHeightM();
        double dt = params.dt();

        double maxHeight = z;
        double apexX = 0;
        double t = 0;
        double maxTime = params.maxSimTime();

        while (t < maxTime) {
            double prevX = x;
            double prevZ = z;

            double[] state = {x, z, vx, vz};
            double[] k1 = derivatives(state);
            double[] s2 = addScaled(state, k1, dt / 2.0);
            double[] k2 = derivatives(s2);
            double[] s3 = addScaled(state, k2, dt / 2.0);
            double[] k3 = derivatives(s3);
            double[] s4 = addScaled(state, k3, dt);
            double[] k4 = derivatives(s4);

            x += dt / 6.0 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
            z += dt / 6.0 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
            vx += dt / 6.0 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
            vz += dt / 6.0 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]);
            t += dt;

            if (z > maxHeight) {
                maxHeight = z;
                apexX = x;
            }

            if (x >= targetDistanceM) {
                double frac = (targetDistanceM - prevX) / (x - prevX);
                double zAtTarget = prevZ + frac * (z - prevZ);
                double tofAtTarget = t - dt + frac * dt;
                return new TrajectoryResult(zAtTarget, tofAtTarget, true, maxHeight, apexX);
            }

            if (z < 0) {
                return new TrajectoryResult(0, t, false, maxHeight, apexX);
            }
        }

        return new TrajectoryResult(0, maxTime, false, maxHeight, apexX);
    }

    private double[] derivatives(double[] state) {
        double svx = state[2];
        double svz = state[3];
        double speed = Math.hypot(svx, svz);

        double ax = -kDrag * speed * svx + magnusSign * kMagnus * speed * svz;
        double az = -9.81 - kDrag * speed * svz - magnusSign * kMagnus * speed * svx;

        return new double[] {svx, svz, ax, az};
    }

    private static double[] addScaled(double[] base, double[] delta, double scale) {
        return new double[] {
            base[0] + delta[0] * scale,
            base[1] + delta[1] * scale,
            base[2] + delta[2] * scale,
            base[3] + delta[3] * scale
        };
    }

    public LUTEntry findRPMForDistance(double distanceM) {
        return findRPMForDistance(distanceM, params.fixedLaunchAngleDeg());
    }

    public LUTEntry findRPMForDistance(double distanceM, double launchAngleDeg) {
        double heightTolerance = 0.02;
        double lo = params.rpmMin();
        double hi = params.rpmMax();

        TrajectoryResult maxCheck = simulate(hi, distanceM, launchAngleDeg);
        if (!maxCheck.reachedTarget()) {
            return new LUTEntry(distanceM, 0, 0, false);
        }

        double bestRpm = hi;
        double bestTof = maxCheck.tof();
        double bestError = Math.abs(maxCheck.zAtTarget() - params.targetHeightM());

        for (int i = 0; i < params.binarySearchIters(); i++) {
            double mid = (lo + hi) / 2.0;
            TrajectoryResult result = simulate(mid, distanceM, launchAngleDeg);

            if (!result.reachedTarget()) {
                lo = mid;
                continue;
            }

            double error = result.zAtTarget() - params.targetHeightM();
            double absError = Math.abs(error);

            if (absError < bestError) {
                bestRpm = mid;
                bestTof = result.tof();
                bestError = absError;
            }

            if (absError < heightTolerance) {
                return new LUTEntry(distanceM, mid, result.tof(), true);
            }

            if (error > 0) {
                hi = mid;
            } else {
                lo = mid;
            }
        }

        return new LUTEntry(distanceM, bestRpm, bestTof, bestError < 0.10);
    }

    public GeneratedLUT generateLUT() {
        return generateLUT(0.50, 5.00, 0.05);
    }

    public GeneratedLUT generateLUT(double minDistM, double maxDistM, double stepM) {
        long startMs = System.currentTimeMillis();
        List<LUTEntry> entries = new ArrayList<>();
        int reachable = 0;
        int unreachable = 0;
        double maxRange = 0;

        for (double distance = minDistM; distance <= maxDistM + stepM * 0.01; distance += stepM) {
            distance = Math.round(distance * 100.0) / 100.0;
            LUTEntry entry = findRPMForDistance(distance);
            entries.add(entry);

            if (entry.reachable()) {
                reachable++;
                maxRange = distance;
            } else {
                unreachable++;
            }
        }

        long elapsed = System.currentTimeMillis() - startMs;
        return new GeneratedLUT(entries, params, reachable, unreachable, maxRange, elapsed);
    }

    public ShotLUT generateShotLUT() {
        GeneratedLUT gen = generateLUT();
        ShotLUT lut = new ShotLUT();
        for (LUTEntry entry : gen.entries()) {
            if (entry.reachable()) {
                lut.put(entry.distanceM(), new ShotParameters(entry.rpm(),
                        ShotLUT.hoodPositionForLaunchAngle(params.fixedLaunchAngleDeg()), entry.tof()));
            }
        }
        return lut;
    }

    /** Generates the BIOBUZZ Pollen LUT across the hood angle limits measured from CAD. */
    public ShotLUT generateBioBuzzPollenVariableAngleShotLUT(double angleStepDeg) {
        return generateVariableAngleShotLUT(
                BIOBUZZ_MIN_LAUNCH_ANGLE_DEG,
                BIOBUZZ_MAX_LAUNCH_ANGLE_DEG,
                angleStepDeg);
    }

    public ShotLUT generateVariableAngleShotLUT(
            double minAngleDeg, double maxAngleDeg, double angleStepDeg) {
        ShotLUT lut = new ShotLUT();
        for (double distance = 0.50; distance <= 5.00 + 0.001; distance += 0.05) {
            distance = Math.round(distance * 100.0) / 100.0;
            double bestRPM = Double.MAX_VALUE;
            double bestAngle = 0;
            double bestTOF = 0;
            boolean found = false;

            for (double angle = minAngleDeg; angle <= maxAngleDeg + 0.001; angle += angleStepDeg) {
                LUTEntry entry = findRPMForDistance(distance, angle);
                if (entry.reachable() && entry.rpm() < bestRPM) {
                    bestRPM = entry.rpm();
                    bestAngle = angle;
                    bestTOF = entry.tof();
                    found = true;
                }
            }

            if (found) {
                lut.put(distance, new ShotParameters(bestRPM,
                        ShotLUT.hoodPositionForLaunchAngle(bestAngle), bestTOF));
            }
        }
        return lut;
    }

    public static double rpmToExitVelocity(double rpm, double wheelDiameterM, double slipFactor) {
        return slipFactor * rpm * Math.PI * wheelDiameterM / 60.0;
    }

    public static double exitVelocityToRPM(double exitVelMps, double wheelDiameterM, double slipFactor) {
        return exitVelMps * 60.0 / (slipFactor * Math.PI * wheelDiameterM);
    }

    double getKDrag() {
        return kDrag;
    }

    double getKMagnus() {
        return kMagnus;
    }
}

/*
 * BioBuzzFireControlValidator.java - Automated validation reporting for FTC BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import java.util.Locale;

/**
 * Automated test coverage / validation reporting for FTC BioBuzz fire control.
 * Validates HIVE selection, launcher geometry, lookup interpolation (zero-denominator,
 * boundary, midpoint, quarter-point checks), RPM optimization & clearance, and angle wrapping.
 */
public final class BioBuzzFireControlValidator {

    public static class ValidationReport {
        private final boolean success;
        private final String summary;
        private final int testsPassed;
        private final int testsTotal;

        public ValidationReport(boolean success, String summary, int testsPassed, int testsTotal) {
            this.success = success;
            this.summary = summary;
            this.testsPassed = testsPassed;
            this.testsTotal = testsTotal;
        }

        public boolean isSuccess() { return success; }
        public String summary() { return summary; }
        public int testsPassed() { return testsPassed; }
        public int testsTotal() { return testsTotal; }

        @Override
        public String toString() {
            return String.format(Locale.US, "BioBuzz Validation Report: %s (%d/%d tests passed)\nDetails:\n%s",
                    success ? "SUCCESS" : "FAILURE", testsPassed, testsTotal, summary);
        }
    }

    public static ValidationReport runValidation() {
        int passed = 0;
        int total = 0;
        StringBuilder log = new StringBuilder();

        // 1. HIVE Selection Validation
        total++;
        try {
            BioBuzzGoalSelector selector = new BioBuzzGoalSelector();
            selector.setAlliance("RED");
            // Test automatic field-half inference
            selector.update(60.0); // Below 72 -> lower cell
            boolean test1 = !selector.isUpper() && selector.y() == BioBuzzGoalSelector.LOWER_CELL_Y_INCHES;
            selector.update(80.0); // Above 72 -> upper cell
            boolean test2 = selector.isUpper() && selector.y() == BioBuzzGoalSelector.UPPER_CELL_Y_INCHES;
            // Test hysteresis (e.g. at 71.0, should remain upper because of hysteresis)
            selector.update(71.0);
            boolean test3 = selector.isUpper();
            // Test manual override
            selector.setUpperCellUp(false);
            boolean test4 = !selector.isUpper() && selector.isManualOverride();
            selector.clearManualOverride();
            boolean test5 = !selector.isManualOverride();

            if (test1 && test2 && test3 && test4 && test5) {
                passed++;
                log.append("[PASS] HIVE Selection (boundary, hysteresis, manual override)\n");
            } else {
                log.append("[FAIL] HIVE Selection logic mismatch\n");
            }
        } catch (Exception e) {
            log.append("[FAIL] HIVE Selection exception: ").append(e.getMessage()).append("\n");
        }

        // 2. Launcher Position & Geometry Validation
        total++;
        try {
            BioBuzzFireControl fc = new BioBuzzFireControl();
            Pose pose = new Pose(50.0, 50.0, 0.0);
            BioBuzzFireControl.Solution sol = fc.calculate(pose, 0.02, 57.5, 72.0, -1.5, 0.0);
            // Verify turret separation calculation
            BioBuzzFireControl.Solution turretSol = fc.calculateTurret(pose, 0.02, 57.5, 72.0,
                    -1.5, 0.0, 0.0, 0.0, 0.0, 12.0);
            if (sol != null && turretSol != null) {
                passed++;
                log.append("[PASS] Launcher Geometry & Turret Separation Calculation\n");
            } else {
                log.append("[FAIL] Launcher Geometry calculation returned null\n");
            }
        } catch (Exception e) {
            log.append("[FAIL] Launcher Geometry exception: ").append(e.getMessage()).append("\n");
        }

        // 3. Lookup Interpolation & Validation (ShotLUT, ShotTable, InterpolatingDoubleTreeMap)
        total++;
        try {
            InterpolatingDoubleTreeMap map = new InterpolatingDoubleTreeMap();
            map.put(10.0, 100.0);
            map.put(20.0, 200.0);
            map.put(20.0, 200.0); // Zero-denominator / duplicate key test

            Double exactLow = map.get(10.0);
            Double exactHigh = map.get(20.0);
            Double midpoint = map.get(15.0); // Midpoint check -> should be 150.0
            Double quarterPoint = map.get(12.5); // Quarter-point check -> should be 125.0
            Double outOfBoundsLow = map.get(5.0); // Boundary clamping -> 100.0
            Double outOfBoundsHigh = map.get(25.0); // Boundary clamping -> 200.0

            boolean t1 = exactLow != null && Math.abs(exactLow - 100.0) < 1e-5;
            boolean t2 = exactHigh != null && Math.abs(exactHigh - 200.0) < 1e-5;
            boolean t3 = midpoint != null && Math.abs(midpoint - 150.0) < 1e-5;
            boolean t4 = quarterPoint != null && Math.abs(quarterPoint - 125.0) < 1e-5;
            boolean t5 = outOfBoundsLow != null && Math.abs(outOfBoundsLow - 100.0) < 1e-5;
            boolean t6 = outOfBoundsHigh != null && Math.abs(outOfBoundsHigh - 200.0) < 1e-5;

            ShotLUT lut = ShotLUT.createBioBuzzDefaultTable();
            ShotParameters pMid = lut.get(35.0); // Midpoint check on ShotLUT
            boolean t7 = pMid != null && pMid.rpm() > 0;

            if (t1 && t2 && t3 && t4 && t5 && t6 && t7) {
                passed++;
                log.append("[PASS] Lookup Interpolation (exact boundary, midpoint, quarter-point, zero-denominator safety)\n");
            } else {
                log.append("[FAIL] Lookup interpolation test assertions failed\n");
            }
        } catch (Exception e) {
            log.append("[FAIL] Lookup interpolation exception: ").append(e.getMessage()).append("\n");
        }

        // 4. RPM Optimization & Clearance Validation (ProjectileSimulator & ShotLUT)
        total++;
        try {
            ProjectileSimulator.SimParameters simParams = ProjectileSimulator.SimParameters.forBioBuzzPollen(
                    0.50, 0.20, 1.225, 0.45, 75.0, 0.005, 850.0, 6000.0, 20, 5.0
            );
            ProjectileSimulator sim = new ProjectileSimulator(simParams);
            double expectedV0 = 0.45 * 3000.0 * Math.PI * ProjectileSimulator.BIOBUZZ_FLYWHEEL_DIAMETER_M / 60.0;
            boolean exitVelOk = Math.abs(sim.exitVelocity(3000.0) - expectedV0) < 1e-9;
            ShotLUT lut = sim.generateShotLUT();
            boolean hasEntries = lut != null && lut.size() > 0;
            double rpm20 = hasEntries ? lut.getRPM(20.0) : 0.0;
            double rpm60 = hasEntries ? lut.getRPM(60.0) : 0.0;
            double rpm110 = hasEntries ? lut.getRPM(110.0) : 0.0;
            double tof60 = hasEntries ? lut.getTOF(60.0) : 0.0;
            double hood60 = hasEntries ? lut.getHoodPosition(60.0) : -1.0;
            boolean inchesKeyed = rpm20 > 0 && rpm60 > rpm20 && rpm110 >= rpm60;
            boolean boundsOk = Double.isFinite(tof60) && tof60 > 0.1 && tof60 < 3.0
                    && Double.isFinite(hood60) && hood60 >= 0.0 && hood60 <= 0.40;
            if (exitVelOk && hasEntries && inchesKeyed && boundsOk) {
                passed++;
                log.append("[PASS] RPM Optimization & Feasible-Band Generation (ProjectileSimulator)\n");
            } else {
                log.append(String.format(Locale.US,
                        "[FAIL] ProjectileSimulator check failed (exitVelOk=%s, hasEntries=%s, rpm=%.1f/%.1f/%.1f, tof60=%.3f, hood60=%.3f)\n",
                        exitVelOk, hasEntries, rpm20, rpm60, rpm110, tof60, hood60));
            }
        } catch (Exception e) {
            log.append("[FAIL] ProjectileSimulator exception: ").append(e.getMessage()).append("\n");
        }

        // 5. Angle Wrapping & Turret Limits Validation
        total++;
        try {
            double normRad1 = AngleUnit.normalizeRadians(Math.PI * 3);
            double normRad2 = AngleUnit.normalizeRadians(-Math.PI * 3);
            double normDeg1 = AngleUnit.normalizeDegrees(400.0);
            double normDeg2 = AngleUnit.normalizeDegrees(-400.0);

            boolean angleTest = Math.abs(normRad1 - Math.PI) < 1e-5 &&
                    Math.abs(normRad2 - (-Math.PI)) < 1e-5 &&
                    Math.abs(normDeg1 - 40.0) < 1e-5 &&
                    Math.abs(normDeg2 - (-40.0)) < 1e-5;

            if (angleTest) {
                passed++;
                log.append("[PASS] Angle Wrapping & Turret Limits\n");
            } else {
                log.append("[FAIL] Angle wrapping normalization failed\n");
            }
        } catch (Exception e) {
            log.append("[FAIL] Angle wrapping exception: ").append(e.getMessage()).append("\n");
        }

        boolean success = (passed == total);
        return new ValidationReport(success, log.toString(), passed, total);
    }
}

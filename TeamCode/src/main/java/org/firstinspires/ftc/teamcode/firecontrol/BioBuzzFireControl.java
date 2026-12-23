/*
 * BioBuzzFireControl.java - FTC adaptation & bridge of frc-fire-control solver for BioBuzz.
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz.
 * See LICENSE in this folder.
 */
package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.math.Pose;

/**
 * Solves a BioBuzz shot using Pedro pose samples and a calibrated shot table or ShotCalculator.
 *
 * <p>Pedro coordinates and launcher offsets are in <b>inches</b> in the configured field frame;
 * angles are in <b>radians</b>. Call calculate once per loop after updating the Follower.
 */
public final class BioBuzzFireControl {

    // Coordinates live in BioBuzzGoalSelector so every fire-control path uses the same target set.

    private static final double VELOCITY_FILTER = 0.4; // Smoothing weight for each new measured velocity sample (0..1)
    private static final double MAX_SAMPLE_DT_SECONDS = 0.1; // Ignore velocity estimates from loop gaps longer than this
    private static final double MAX_CALIBRATED_SPEED_IN_PER_SEC = 120.0; // Reject solutions above this robot speed
    private static final int MAX_SOLVE_ITERATIONS = 3; // Fixed-cost flight-time / aim-point refinement passes
    public static double LOOP_AND_FEEDER_LATENCY_SECONDS = 0.32; // 70 ms loop + 250 ms gate/feed delay; tune on-robot
    private static final double DISTANCE_CONVERGENCE_INCHES = 0.05; // Stop refining when range changes less than this

    public static final class Solution {
        private static final Solution INVALID = new Solution(false, 0, 0, 0, 0, 0);

        private final boolean valid;
        private final double rpm;
        private final double hoodPosition;
        private final double fieldHeadingRadians;
        private final double timeOfFlightSeconds;
        private final double launcherDistanceInches;

        private Solution(boolean valid, double rpm, double hoodPosition,
                         double fieldHeadingRadians, double timeOfFlightSeconds,
                         double launcherDistanceInches) {
            this.valid = valid;
            this.rpm = rpm;
            this.hoodPosition = hoodPosition;
            this.fieldHeadingRadians = fieldHeadingRadians;
            this.timeOfFlightSeconds = timeOfFlightSeconds;
            this.launcherDistanceInches = launcherDistanceInches;
        }

        public boolean isValid() { return valid; }
        public double rpm() { return rpm; }
        public double hoodPosition() { return hoodPosition; }
        public double fieldHeadingRadians() { return fieldHeadingRadians; }
        public double timeOfFlightSeconds() { return timeOfFlightSeconds; }
        public double launcherDistanceInches() { return launcherDistanceInches; }
    }

    private final ShotTable shotTable;
    private final ShotCalculator shotCalculator;
    private boolean havePreviousPose;
    private double previousX, previousY, previousHeading;
    private double velocityX, velocityY, angularVelocity;

    public BioBuzzFireControl(ShotTable shotTable) {
        if (shotTable == null) throw new IllegalArgumentException("shotTable cannot be null");
        this.shotTable = shotTable;
        this.shotCalculator = new ShotCalculator();
    }

    public BioBuzzFireControl(ShotCalculator shotCalculator) {
        if (shotCalculator == null) throw new IllegalArgumentException("shotCalculator cannot be null");
        this.shotTable = new ShotTable();
        this.shotCalculator = shotCalculator;
    }

    public BioBuzzFireControl() {
        this.shotTable = new ShotTable();
        this.shotCalculator = new ShotCalculator();
        this.shotCalculator.loadShotLUT(ShotLUT.createBioBuzzDefaultTable());
    }

    public ShotTable getShotTable() {
        return shotTable;
    }

    public ShotCalculator getShotCalculator() {
        return shotCalculator;
    }

    /** Gets the explicitly selected upward-facing alliance CELL target (in inches). */
    public static Translation2d getGoalPosition(boolean isRedAlliance, boolean upperCellUp) {
        BioBuzzGoalSelector selector = new BioBuzzGoalSelector();
        selector.setAlliance(isRedAlliance ? "RED" : "BLUE");
        selector.setUpperCellUp(upperCellUp);
        return selector.getGoalPosition();
    }

    public enum HoodMode {
        FIXED_HOOD,
        DYNAMIC_HOOD
    }

    private HoodMode hoodMode = HoodMode.DYNAMIC_HOOD;

    public void setHoodMode(HoodMode hoodMode) {
        if (hoodMode != null) {
            this.hoodMode = hoodMode;
        }
    }

    public HoodMode getHoodMode() {
        return hoodMode;
    }

    /**
     * Calculate BioBuzz firing solution using target Translation2d.
     */
    public Solution calculate(Pose pose, double dtSeconds, Translation2d goalPosition,
                              double launcherForwardOffsetInches, double launcherLeftOffsetInches) {
        if (goalPosition == null) return Solution.INVALID;
        return calculate(pose, dtSeconds, goalPosition.getX(), goalPosition.getY(),
                launcherForwardOffsetInches, launcherLeftOffsetInches);
    }

    /**
     * Calculates using explicit goal coordinates. Estimates robot motion, solves the compensated
     * launch point, and returns heading, RPM, hood position, and flight time. Invalid or stale
     * inputs produce INVALID.
     */
    public Solution calculate(Pose pose, double dtSeconds, double goalXInches, double goalYInches,
                              double launcherForwardOffsetInches, double launcherLeftOffsetInches) {
        if (pose == null || !finite(pose.x(), pose.y(), pose.heading(),
                goalXInches, goalYInches, launcherForwardOffsetInches,
                launcherLeftOffsetInches)) {
            resetPoseHistory();
            return Solution.INVALID;
        }

        updateVelocity(pose, dtSeconds);
        if (!havePreviousPose || Math.hypot(velocityX, velocityY) > MAX_CALIBRATED_SPEED_IN_PER_SEC) {
            return Solution.INVALID;
        }

        double heading = pose.heading();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double offsetX = launcherForwardOffsetInches * cos - launcherLeftOffsetInches * sin;
        double offsetY = launcherForwardOffsetInches * sin + launcherLeftOffsetInches * cos;
        double launcherX = pose.x() + offsetX;
        double launcherY = pose.y() + offsetY;

        double launchVelocityX = velocityX - angularVelocity * offsetY;
        double launchVelocityY = velocityY + angularVelocity * offsetX;

        double aimX = goalXInches;
        double aimY = goalYInches;
        double distance = Math.hypot(aimX - launcherX, aimY - launcherY);
        ShotParameters parameters = shotTable.get(distance);
        if (parameters == null) {
            double calcRpm = shotCalculator.getBaseRPM(distance);
            if (calcRpm <= 0) return Solution.INVALID;
            parameters = new ShotParameters(calcRpm, shotCalculator.getHoodPosition(distance), shotCalculator.getTimeOfFlight(distance));
        }

        // Lead the goal by flight time plus measured loop/feeder delay, refining range and
        // shot parameters each pass. The returned RPM and hood therefore match the virtual goal.
        double latencySeconds = Double.isFinite(LOOP_AND_FEEDER_LATENCY_SECONDS)
                ? Math.max(0.0, LOOP_AND_FEEDER_LATENCY_SECONDS) : 0.0;
        for (int i = 0; i < MAX_SOLVE_ITERATIONS; i++) {
            double predictionSeconds = parameters.timeOfFlightSeconds() + latencySeconds;
            aimX = goalXInches - launchVelocityX * predictionSeconds;
            aimY = goalYInches - launchVelocityY * predictionSeconds;
            double nextDistance = Math.hypot(aimX - launcherX, aimY - launcherY);
            ShotParameters next = shotTable.get(nextDistance);
            if (next == null) {
                double calcRpm = shotCalculator.getBaseRPM(nextDistance);
                if (calcRpm <= 0) return Solution.INVALID;
                next = new ShotParameters(calcRpm, shotCalculator.getHoodPosition(nextDistance), shotCalculator.getTimeOfFlight(nextDistance));
            }

            double distanceChange = Math.abs(nextDistance - distance);
            distance = nextDistance;
            parameters = next;
            if (distanceChange <= DISTANCE_CONVERGENCE_INCHES) break;
        }

        double fieldHeading = Math.atan2(aimY - launcherY, aimX - launcherX);
        double hoodPos = (hoodMode == HoodMode.FIXED_HOOD) ? 0.0 : parameters.hoodPosition();
        return new Solution(true, parameters.rpm(), hoodPos,
                fieldHeading, parameters.timeOfFlightSeconds(), distance);
    }

    /**
     * Calculates firing solution with explicit turret pivot offset, turret rotation angle,
     * ball exit offset from turret pivot, and exit height. Avoids double-applying offsets or rotations.
     */
    public Solution calculateTurret(Pose pose, double dtSeconds, double goalXInches, double goalYInches,
                                    double turretPivotForwardOffsetInches, double turretPivotLeftOffsetInches,
                                    double turretAngleRadians,
                                    double ballExitForwardOffsetInches, double ballExitLeftOffsetInches,
                                    double ballExitHeightInches) {
        if (pose == null || !finite(pose.x(), pose.y(), pose.heading(),
                goalXInches, goalYInches, turretPivotForwardOffsetInches, turretPivotLeftOffsetInches,
                turretAngleRadians, ballExitForwardOffsetInches, ballExitLeftOffsetInches, ballExitHeightInches)) {
            resetPoseHistory();
            return Solution.INVALID;
        }

        updateVelocity(pose, dtSeconds);
        if (!havePreviousPose || Math.hypot(velocityX, velocityY) > MAX_CALIBRATED_SPEED_IN_PER_SEC) {
            return Solution.INVALID;
        }

        double heading = pose.heading();
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);

        // 1. Turret pivot position in field coordinates
        double pivotOffsetX = turretPivotForwardOffsetInches * cosH - turretPivotLeftOffsetInches * sinH;
        double pivotOffsetY = turretPivotForwardOffsetInches * sinH + turretPivotLeftOffsetInches * cosH;
        double pivotX = pose.x() + pivotOffsetX;
        double pivotY = pose.y() + pivotOffsetY;

        // 2. Actual turret rotation angle in field coordinates
        double turretFieldAngle = heading + turretAngleRadians;
        double cosT = Math.cos(turretFieldAngle);
        double sinT = Math.sin(turretFieldAngle);

        // 3. Ball exit position in field coordinates from turret pivot
        double exitOffsetX = ballExitForwardOffsetInches * cosT - ballExitLeftOffsetInches * sinT;
        double exitOffsetY = ballExitForwardOffsetInches * sinT + ballExitLeftOffsetInches * cosT;
        double launcherX = pivotX + exitOffsetX;
        double launcherY = pivotY + exitOffsetY;

        // 4. Launcher velocity incorporating chassis velocity and robot rotation omega
        double launchVelocityX = velocityX - angularVelocity * (launcherY - pose.y());
        double launchVelocityY = velocityY + angularVelocity * (launcherX - pose.x());

        double aimX = goalXInches;
        double aimY = goalYInches;
        double distance = Math.hypot(aimX - launcherX, aimY - launcherY);
        ShotParameters parameters = shotTable.get(distance);
        if (parameters == null) {
            double calcRpm = shotCalculator.getBaseRPM(distance);
            if (calcRpm <= 0) return Solution.INVALID;
            parameters = new ShotParameters(calcRpm, shotCalculator.getHoodPosition(distance), shotCalculator.getTimeOfFlight(distance));
        }

        double latencySeconds = Double.isFinite(LOOP_AND_FEEDER_LATENCY_SECONDS)
                ? Math.max(0.0, LOOP_AND_FEEDER_LATENCY_SECONDS) : 0.0;
        for (int i = 0; i < MAX_SOLVE_ITERATIONS; i++) {
            double predictionSeconds = parameters.timeOfFlightSeconds() + latencySeconds;
            aimX = goalXInches - launchVelocityX * predictionSeconds;
            aimY = goalYInches - launchVelocityY * predictionSeconds;
            double nextDistance = Math.hypot(aimX - launcherX, aimY - launcherY);
            ShotParameters next = shotTable.get(nextDistance);
            if (next == null) {
                double calcRpm = shotCalculator.getBaseRPM(nextDistance);
                if (calcRpm <= 0) return Solution.INVALID;
                next = new ShotParameters(calcRpm, shotCalculator.getHoodPosition(nextDistance), shotCalculator.getTimeOfFlight(nextDistance));
            }

            double distanceChange = Math.abs(nextDistance - distance);
            distance = nextDistance;
            parameters = next;
            if (distanceChange <= DISTANCE_CONVERGENCE_INCHES) break;
        }

        double fieldHeading = Math.atan2(aimY - launcherY, aimX - launcherX);
        double hoodPos = (hoodMode == HoodMode.FIXED_HOOD) ? 0.0 : parameters.hoodPosition();
        return new Solution(true, parameters.rpm(), hoodPos,
                fieldHeading, parameters.timeOfFlightSeconds(), distance);
    }

    public void resetPoseHistory() {
        havePreviousPose = false;
        velocityX = velocityY = angularVelocity = 0;
    }

    private void updateVelocity(Pose pose, double dtSeconds) {
        if (!havePreviousPose) {
            rememberPose(pose);
            havePreviousPose = true;
            return;
        }
        if (!Double.isFinite(dtSeconds) || dtSeconds <= 0 || dtSeconds > MAX_SAMPLE_DT_SECONDS) {
            velocityX = velocityY = angularVelocity = 0;
            rememberPose(pose);
            return;
        }

        double measuredVx = (pose.x() - previousX) / dtSeconds;
        double measuredVy = (pose.y() - previousY) / dtSeconds;
        double measuredOmega = wrapRadians(pose.heading() - previousHeading) / dtSeconds;
        velocityX += VELOCITY_FILTER * (measuredVx - velocityX);
        velocityY += VELOCITY_FILTER * (measuredVy - velocityY);
        angularVelocity += VELOCITY_FILTER * (measuredOmega - angularVelocity);
        rememberPose(pose);
    }

    private void rememberPose(Pose pose) {
        previousX = pose.x();
        previousY = pose.y();
        previousHeading = pose.heading();
    }

    private static double wrapRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }

    private static boolean finite(double... values) {
        for (double value : values) if (!Double.isFinite(value)) return false;
        return true;
    }
}

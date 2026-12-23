/*
 * ShotCalculator.java - Newton-method SOTM fire control with drag compensation for FTC BioBuzz
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.math.Pose;

/**
 * Shoot-on-the-move fire control solver for FTC BioBuzz. Figures out what RPM and heading
 * your robot needs while you're driving around. It accounts for robot velocity, launcher offset,
 * processing latency, and drag on the ball during flight.
 *
 * <p>All positions and distances are in <b>inches</b> (matching Pedro Pathing field coordinates),
 * speeds in <b>inches/second</b>, and angles in <b>radians</b>.
 */
public class ShotCalculator {

    /** The result of calculate(). RPM to spin up, time of flight, heading to aim at, and a 0-100 confidence score. */
    public static class LaunchParameters {
        public static final LaunchParameters INVALID =
                new LaunchParameters(0, 0, new Rotation2d(), 0, false, 0, 0, 0, false);

        private final double rpm;
        private final double timeOfFlightSec;
        private final Rotation2d driveAngle;
        private final double driveAngularVelocityRadPerSec;
        private final boolean isValid;
        private final double confidence;
        private final double solvedDistanceInches;
        private final int iterationsUsed;
        private final boolean warmStartUsed;

        public LaunchParameters(
                double rpm,
                double timeOfFlightSec,
                Rotation2d driveAngle,
                double driveAngularVelocityRadPerSec,
                boolean isValid,
                double confidence,
                double solvedDistanceInches,
                int iterationsUsed,
                boolean warmStartUsed) {
            this.rpm = rpm;
            this.timeOfFlightSec = timeOfFlightSec;
            this.driveAngle = driveAngle;
            this.driveAngularVelocityRadPerSec = driveAngularVelocityRadPerSec;
            this.isValid = isValid;
            this.confidence = confidence;
            this.solvedDistanceInches = solvedDistanceInches;
            this.iterationsUsed = iterationsUsed;
            this.warmStartUsed = warmStartUsed;
        }

        public double rpm() { return rpm; }
        public double timeOfFlightSec() { return timeOfFlightSec; }
        public Rotation2d driveAngle() { return driveAngle; }
        public double driveAngularVelocityRadPerSec() { return driveAngularVelocityRadPerSec; }
        public boolean isValid() { return isValid; }
        public double confidence() { return confidence; }
        public double solvedDistanceInches() { return solvedDistanceInches; }
        public double solvedDistanceMeters() { return solvedDistanceInches * 0.0254; }
        public int iterationsUsed() { return iterationsUsed; }
        public boolean warmStartUsed() { return warmStartUsed; }
    }

    /**
     * All the state the solver needs from your robot each cycle.
     */
    public static class ShotInputs {
        private final Pose2d robotPose;
        private final ChassisSpeeds fieldVelocity;
        private final ChassisSpeeds robotVelocity;
        private final Translation2d hubCenter;
        private final Translation2d hubForward;
        private final double visionConfidence;
        private final double pitchDeg;
        private final double rollDeg;

        public ShotInputs(
                Pose2d robotPose,
                ChassisSpeeds fieldVelocity,
                ChassisSpeeds robotVelocity,
                Translation2d hubCenter,
                Translation2d hubForward,
                double visionConfidence,
                double pitchDeg,
                double rollDeg) {
            this.robotPose = robotPose;
            this.fieldVelocity = fieldVelocity;
            this.robotVelocity = robotVelocity;
            this.hubCenter = hubCenter;
            this.hubForward = hubForward;
            this.visionConfidence = visionConfidence;
            this.pitchDeg = pitchDeg;
            this.rollDeg = rollDeg;
        }

        public ShotInputs(
                Pose2d robotPose,
                ChassisSpeeds fieldVelocity,
                ChassisSpeeds robotVelocity,
                Translation2d hubCenter,
                Translation2d hubForward,
                double visionConfidence) {
            this(robotPose, fieldVelocity, robotVelocity, hubCenter, hubForward, visionConfidence, 0.0, 0.0);
        }

        /** Pedro Pose convenience constructor */
        public ShotInputs(
                Pose pedroPose,
                ChassisSpeeds fieldVelocity,
                ChassisSpeeds robotVelocity,
                Translation2d hubCenter,
                Translation2d hubForward,
                double visionConfidence) {
            this(new Pose2d(pedroPose), fieldVelocity, robotVelocity, hubCenter, hubForward, visionConfidence, 0.0, 0.0);
        }

        public Pose2d robotPose() { return robotPose; }
        public ChassisSpeeds fieldVelocity() { return fieldVelocity; }
        public ChassisSpeeds robotVelocity() { return robotVelocity; }
        public Translation2d hubCenter() { return hubCenter; }
        public Translation2d hubForward() { return hubForward; }
        public double visionConfidence() { return visionConfidence; }
        public double pitchDeg() { return pitchDeg; }
        public double rollDeg() { return rollDeg; }
    }

    /** Tuning parameters configured for FTC BioBuzz; tune these to match robot geometry and sensor timing. */
    public static class Config {
        // Launcher geometry (inches, measured from robot center)
        public double launcherOffsetX = -1.43995; // -36.574625 mm, behind robot center
        public double launcherOffsetY = 0.0; // Left offset from robot center (inches)

        // Scoring distance bounds (inches); shots outside this interval are rejected
        public double minScoringDistance = 15.0; // Closest distance accepted by the solver
        public double maxScoringDistance = 140.0; // Farthest distance accepted by the solver

        // Newton solver and flight-time bounds
        public int maxIterations = 25; // Maximum iterations for the moving-shot TOF solve
        public double convergenceTolerance = 0.001; // Stop when TOF changes by less than this (seconds)
        public double tofMin = 0.05; // Minimum allowed solved flight time (seconds)
        public double tofMax = 5.0; // Maximum allowed solved flight time (seconds)

        // Robot speed thresholds (inches/second)
        public double minSOTMSpeed = 3.0; // Below this, skip motion compensation
        public double maxSOTMSpeed = 100.0; // Above this, reject the shot solution

        // Latency compensation (milliseconds)
        public double phaseDelayMs = 30.0; // Pose/vision sample age before aiming begins
        public double mechLatencyMs = 40.0; // Shooter response delay added to flight time

        public double sotmDragCoeff = 0.006; // Horizontal velocity decay rate used for moving-shot compensation (1/second)

        // Relative weights used to combine confidence components; larger values matter more
        public double wConvergence = 1.0; // Solver convergence quality weight
        public double wVelocityStability = 0.8; // Weight for how stable robot speed is
        public double wVisionConfidence = 1.2; // Weight for vision measurement confidence
        public double wHeadingAccuracy = 1.5; // Weight for aim-heading error
        public double wDistanceInRange = 0.5; // Weight for proximity to calibrated range limits

        public double headingMaxErrorRad = Math.toRadians(15); // Base heading-error tolerance (radians)
        public double headingSpeedScalar = 0.02; // Tightens heading tolerance as speed increases (per in/s)
        public double headingReferenceDistance = 80.0; // Distance used to scale heading tolerance (inches)

        public double maxTiltDeg = 5.0; // Reject shots when pitch or roll exceeds this angle
        public double shooterAngleOffsetRad = 0.0; // Fixed aim offset from robot forward (radians)
    }

    private final Config config;
    private final InterpolatingDoubleTreeMap rpmMap = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap tofMap = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap correctionRpmMap = new InterpolatingDoubleTreeMap();
    private final InterpolatingDoubleTreeMap correctionTofMap = new InterpolatingDoubleTreeMap();

    private ShotLUT shotLUT = null;
    private double rpmOffset = 0;

    private double previousTOF = -1;
    private double previousSpeed = 0;

    private double prevRobotVx = 0;
    private double prevRobotVy = 0;
    private double prevRobotOmega = 0;

    public ShotCalculator(Config config) {
        this.config = config;
    }

    /** Default constructor pre-configured with FTC BioBuzz defaults. */
    public ShotCalculator() {
        this(new Config());
    }

    public void loadLUTEntry(double distanceInches, double rpm, double tof) {
        rpmMap.put(distanceInches, rpm);
        tofMap.put(distanceInches, tof);
    }

    double effectiveRPM(double distanceInches) {
        double base = shotLUT != null ? shotLUT.getRPM(distanceInches) : (rpmMap.get(distanceInches) != null ? rpmMap.get(distanceInches) : 0.0);
        Double correction = correctionRpmMap.get(distanceInches);
        return base + (correction != null ? correction : 0.0) + rpmOffset;
    }

    double effectiveTOF(double distanceInches) {
        double base = shotLUT != null ? shotLUT.getTOF(distanceInches) : (tofMap.get(distanceInches) != null ? tofMap.get(distanceInches) : 0.0);
        Double correction = correctionTofMap.get(distanceInches);
        return base + (correction != null ? correction : 0.0);
    }

    private double dragCompensatedTOF(double tof) {
        double c = config.sotmDragCoeff;
        if (c < 1e-6) return tof;
        return (1.0 - Math.exp(-c * tof)) / c;
    }

    private static final double DERIV_H = 0.5; // 0.5 inch step

    double tofMapDerivative(double d) {
        double tHigh = effectiveTOF(d + DERIV_H);
        double tLow = effectiveTOF(d - DERIV_H);
        return (tHigh - tLow) / (2.0 * DERIV_H);
    }

    /**
     * Solves the moving shot: predicts robot pose at phase delay, then iterates flight time
     * against the distance-dependent table until the compensated aim point converges.
     */
    public LaunchParameters calculate(ShotInputs inputs) {
        if (inputs == null || inputs.robotPose() == null || inputs.fieldVelocity() == null || inputs.robotVelocity() == null) {
            return LaunchParameters.INVALID;
        }

        Pose2d rawPose = inputs.robotPose();
        ChassisSpeeds fieldVel = inputs.fieldVelocity();
        ChassisSpeeds robotVel = inputs.robotVelocity();

        double poseX = rawPose.getX();
        double poseY = rawPose.getY();

        if (Double.isNaN(poseX) || Double.isNaN(poseY) || Double.isInfinite(poseX) || Double.isInfinite(poseY)) {
            return LaunchParameters.INVALID;
        }

        double dt = config.phaseDelayMs / 1000.0;
        double ax = (robotVel.vxMetersPerSecond - prevRobotVx) / 0.02;
        double ay = (robotVel.vyMetersPerSecond - prevRobotVy) / 0.02;
        double aOmega = (robotVel.omegaRadiansPerSecond - prevRobotOmega) / 0.02;

        Pose2d compensatedPose = rawPose.exp(
                new Twist2d(
                        robotVel.vxMetersPerSecond * dt + 0.5 * ax * dt * dt,
                        robotVel.vyMetersPerSecond * dt + 0.5 * ay * dt * dt,
                        robotVel.omegaRadiansPerSecond * dt + 0.5 * aOmega * dt * dt));

        prevRobotVx = robotVel.vxMetersPerSecond;
        prevRobotVy = robotVel.vyMetersPerSecond;
        prevRobotOmega = robotVel.omegaRadiansPerSecond;

        double robotX = compensatedPose.getX();
        double robotY = compensatedPose.getY();
        double heading = compensatedPose.getRotation().getRadians();

        Translation2d hubCenter = inputs.hubCenter();
        double hubX = hubCenter.getX();
        double hubY = hubCenter.getY();

        Translation2d hubForward = inputs.hubForward();
        double dot = (hubX - robotX) * hubForward.getX() + (hubY - robotY) * hubForward.getY();
        if (dot < 0) {
            return LaunchParameters.INVALID;
        }

        if (Math.abs(inputs.pitchDeg()) > config.maxTiltDeg || Math.abs(inputs.rollDeg()) > config.maxTiltDeg) {
            return LaunchParameters.INVALID;
        }

        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        double launcherX = robotX + config.launcherOffsetX * cosH - config.launcherOffsetY * sinH;
        double launcherY = robotY + config.launcherOffsetX * sinH + config.launcherOffsetY * cosH;

        double launcherFieldOffX = config.launcherOffsetX * cosH - config.launcherOffsetY * sinH;
        double launcherFieldOffY = config.launcherOffsetX * sinH + config.launcherOffsetY * cosH;
        double omega = fieldVel.omegaRadiansPerSecond;
        double vx = fieldVel.vxMetersPerSecond + (-launcherFieldOffY) * omega;
        double vy = fieldVel.vyMetersPerSecond + launcherFieldOffX * omega;

        double rx = hubX - launcherX;
        double ry = hubY - launcherY;

        double distance = Math.hypot(rx, ry);
        if (distance < config.minScoringDistance || distance > config.maxScoringDistance) {
            return LaunchParameters.INVALID;
        }

        double robotSpeed = Math.hypot(vx, vy);

        if (robotSpeed > config.maxSOTMSpeed) {
            return LaunchParameters.INVALID;
        }

        boolean velocityFiltered = robotSpeed < config.minSOTMSpeed;
        double solvedTOF;
        double projDist;
        int iterationsUsed;
        boolean warmStartUsed;

        if (velocityFiltered) {
            solvedTOF = effectiveTOF(distance);
            projDist = distance;
            iterationsUsed = 0;
            warmStartUsed = false;
        } else {
            int maxIter = config.maxIterations;
            double convTol = config.convergenceTolerance;

            double tof;
            if (previousTOF > 0) {
                tof = previousTOF;
                warmStartUsed = true;
            } else {
                tof = effectiveTOF(distance);
                warmStartUsed = false;
            }

            projDist = distance;
            iterationsUsed = 0;

            // Newton updates solve TOF = table TOF(projected distance during flight).
            for (int i = 0; i < maxIter; i++) {
                double prevTOF = tof;

                double c = config.sotmDragCoeff;
                double dragExp = c < 1e-6 ? 1.0 : Math.exp(-c * tof);
                double driftTOF = c < 1e-6 ? tof : (1.0 - dragExp) / c;

                double prx = rx - vx * driftTOF;
                double pry = ry - vy * driftTOF;
                projDist = Math.hypot(prx, pry);

                if (projDist < 0.1) {
                    tof = effectiveTOF(distance);
                    iterationsUsed = maxIter + 1;
                    break;
                }

                double lookupTOF = effectiveTOF(projDist);

                double dPrime = -dragExp * (prx * vx + pry * vy) / projDist;
                double gPrime = tofMapDerivative(projDist);

                double f = lookupTOF - tof;
                double fPrime = gPrime * dPrime - 1.0;

                if (Math.abs(fPrime) > 0.01) {
                    tof = tof - f / fPrime;
                } else {
                    tof = lookupTOF;
                }

                tof = MathUtil.clamp(tof, config.tofMin, config.tofMax);
                iterationsUsed = i + 1;

                if (Math.abs(tof - prevTOF) < convTol) {
                    break;
                }
            }

            if (tof > config.tofMax || tof < 0.0 || Double.isNaN(tof)) {
                tof = effectiveTOF(distance);
                iterationsUsed = maxIter + 1;
            }

            solvedTOF = tof;
        }

        previousTOF = solvedTOF;

        double effectiveTOF = solvedTOF + config.mechLatencyMs / 1000.0;

        double effectiveRPMValue = effectiveRPM(projDist);

        double compTargetX;
        double compTargetY;
        if (velocityFiltered) {
            compTargetX = hubX;
            compTargetY = hubY;
        } else {
            double headingDriftTOF = dragCompensatedTOF(solvedTOF);
            compTargetX = hubX - vx * headingDriftTOF;
            compTargetY = hubY - vy * headingDriftTOF;
        }

        double aimX = compTargetX - robotX;
        double aimY = compTargetY - robotY;

        Rotation2d driveAngle = new Rotation2d(aimX, aimY);
        if (config.shooterAngleOffsetRad != 0.0) {
            driveAngle = driveAngle.plus(new Rotation2d(config.shooterAngleOffsetRad));
        }

        double headingErrorRad = MathUtil.angleModulus(driveAngle.getRadians() - heading);

        double driveAngularVelocity = 0;
        if (!velocityFiltered && distance > 1.0) {
            double tangentialVel = (ry * vx - rx * vy) / distance;
            driveAngularVelocity = tangentialVel / distance;
        }

        double solverQuality;
        if (velocityFiltered) {
            solverQuality = 1.0;
        } else {
            int maxIter = config.maxIterations;
            if (iterationsUsed > maxIter) {
                solverQuality = 0.0;
            } else if (iterationsUsed <= 3) {
                solverQuality = 1.0;
            } else {
                solverQuality = MathUtil.interpolate(1.0, 0.1, (double) (iterationsUsed - 3) / (maxIter - 3));
            }
        }

        double confidence = computeConfidence(
                solverQuality,
                robotSpeed,
                headingErrorRad,
                distance,
                inputs.visionConfidence());

        previousSpeed = robotSpeed;

        return new LaunchParameters(
                effectiveRPMValue,
                effectiveTOF,
                driveAngle,
                driveAngularVelocity,
                true,
                confidence,
                distance,
                iterationsUsed,
                warmStartUsed);
    }

    private double computeConfidence(
            double solverQuality,
            double currentSpeed,
            double headingErrorRad,
            double distance,
            double visionConfidence) {
        double convergenceQuality = solverQuality;

        double speedDelta = Math.abs(currentSpeed - previousSpeed);
        double velocityStability = MathUtil.clamp(1.0 - speedDelta / 20.0, 0, 1);

        double visionConf = MathUtil.clamp(visionConfidence, 0, 1);

        double distanceScale = MathUtil.clamp(
                config.headingReferenceDistance / distance,
                0.5,
                2.0);
        double speedScale = 1.0 / (1.0 + config.headingSpeedScalar * currentSpeed);
        double scaledMaxError = config.headingMaxErrorRad * distanceScale * speedScale;
        double headingErr = Math.abs(headingErrorRad);
        double headingAccuracy = MathUtil.clamp(1.0 - headingErr / scaledMaxError, 0, 1);

        double rangeSpan = config.maxScoringDistance - config.minScoringDistance;
        double rangeFraction = (distance - config.minScoringDistance) / rangeSpan;
        double distInRange = 1.0 - 2.0 * Math.abs(rangeFraction - 0.5);
        distInRange = MathUtil.clamp(distInRange, 0, 1);

        double[] c = {convergenceQuality, velocityStability, visionConf, headingAccuracy, distInRange};
        double[] w = {
                config.wConvergence,
                config.wVelocityStability,
                config.wVisionConfidence,
                config.wHeadingAccuracy,
                config.wDistanceInRange
        };

        double sumW = 0;
        double logSum = 0;
        for (int i = 0; i < 5; i++) {
            if (c[i] <= 0) return 0;
            logSum += w[i] * Math.log(c[i]);
            sumW += w[i];
        }

        if (sumW <= 0) return 0;

        double composite = Math.exp(logSum / sumW) * 100.0;
        return MathUtil.clamp(composite, 0, 100);
    }

    public void addRpmCorrection(double distanceInches, double deltaRpm) {
        correctionRpmMap.put(distanceInches, deltaRpm);
    }

    public void addTofCorrection(double distanceInches, double deltaTof) {
        correctionTofMap.put(distanceInches, deltaTof);
    }

    public void clearCorrections() {
        correctionRpmMap.clear();
        correctionTofMap.clear();
    }

    public void adjustOffset(double delta) {
        rpmOffset = MathUtil.clamp(rpmOffset + delta, -200, 200);
    }

    public void resetOffset() {
        rpmOffset = 0;
    }

    public double getOffset() {
        return rpmOffset;
    }

    public double getTimeOfFlight(double distanceInches) {
        return effectiveTOF(distanceInches);
    }

    public double getBaseRPM(double distanceInches) {
        if (shotLUT != null) return shotLUT.getRPM(distanceInches);
        Double val = rpmMap.get(distanceInches);
        return val != null ? val : 0.0;
    }

    public void resetWarmStart() {
        previousTOF = -1;
        previousSpeed = 0;
        prevRobotVx = 0;
        prevRobotVy = 0;
        prevRobotOmega = 0;
    }

    public void loadShotLUT(ShotLUT lut) {
        this.shotLUT = lut;
    }

    public ShotLUT getShotLUT() {
        return shotLUT;
    }

    public double getHoodPosition(double distanceInches) {
        if (shotLUT != null) return shotLUT.getHoodPosition(distanceInches);
        return 0;
    }

    /** Legacy alias for callers that used the old name for the servo position. */
    public double getHoodAngle(double distanceInches) {
        return getHoodPosition(distanceInches);
    }

    InterpolatingDoubleTreeMap getRpmMap() {
        return rpmMap;
    }

    InterpolatingDoubleTreeMap getTofMap() {
        return tofMap;
    }
}

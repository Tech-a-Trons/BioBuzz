/*
 * BioBuzzTurret.java - 360-Degree Servo Turret tracker integrated with BioBuzz Fire Control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Dynamic 360-degree servo turret tracker integrated with BioBuzz Fire Control.
 * Tracks a field-relative goal direction (or virtual goal), applies feedforward to counter robot rotation (-omega),
 * compensates for loop/feeder latency, and commands turret servos, hood servo, and RPM every loop.
 */
public class BioBuzzTurret {

    // Configurable PID gains for turret tracking
    public static double P = 12; // Proportional gain
    public static double I = 0.0;  // Integral gain
    public static double D = 0.0;  // Derivative gain

    // Aliases for kP, kI, kD naming convention
    public static double kP = P;
    public static double kI = I;
    public static double kD = D;

    public static double MAX_INTEGRAL = 50.0; // Anti-windup limit for integral term

    // 360 Degree Travel Limits & Servo Calibration (Front = 0.53 at 0 deg relative)
    public static final double MIN_DEG = -180.0, MAX_DEG = 180.0; // 360-degree safe travel limits
    public static final double SERVO_MIN_POS = 0.00;    // Servo position at MIN_DEG (-180 deg / Back)
    public static final double SERVO_CENTER_POS = 0.53; // Servo position when aimed straight forward (0 deg / Front)
    public static final double SERVO_MAX_POS = 1.00;    // Servo position at MAX_DEG (+180 deg / Back)

    private static final InterpolatingDoubleTreeMap SERVO_LUT = new InterpolatingDoubleTreeMap();
    static {
        SERVO_LUT.put(-180.0, 0.00); // 270 deg Pedro (Facing Back)
        SERVO_LUT.put(-90.0,  0.26); // 0 deg Pedro (Facing Left)
        SERVO_LUT.put(-45.0,  0.40); // 45 deg Pedro
        SERVO_LUT.put(0.0,    0.53); // 90 deg Pedro (Facing Goal in front)
        SERVO_LUT.put(45.0,   0.66); // 135 deg Pedro
        SERVO_LUT.put(90.0,   0.79); // 180 deg Pedro (Facing Right)
        SERVO_LUT.put(180.0,  0.00); // 270 deg Pedro (Facing Back)
    }

    public static double TURRET_SIGN = -1.0; // Positive relative angle increases servo position toward 0.79
    public static double ZERO_OFFSET_DEG = 0.0; // Corrects turret-forward alignment
    public static double OMEGA_ALPHA = 0.4; // Heading-rate filter (0..1)
    public static double VEL_ALPHA = 0.4; // X/Y velocity filter (0..1)

    private Servo turretServo1;
    private Servo turretServo2;
    private Servo hoodServo;
    private Follower follower;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFireControl fireControl;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean haveLast = false;
    private double lastX, lastY, lastH;
    private double omega = 0, vx = 0, vy = 0;
    private double ffRate = 0; // Feedforward rate in deg/s countering robot rotation (-omega)

    private double desiredDeg = 0;
    private double currentDeg = 0;
    private double targetDeg = 0;
    private double errorDeg = 0;
    private double servoPos = SERVO_CENTER_POS;
    private double targetHoodPos = 0.0;

    // Internal PID state
    private double integral = 0;
    private double lastError = 0;
    private double lastDerivative = 0;
    private double pidOutput = 0;

    public void init(HardwareMap hardwareMap, Follower follower, BioBuzzGoalSelector goalSelector) {
        this.follower = follower;
        this.goalSelector = goalSelector;
        this.fireControl = new BioBuzzFireControl();

        turretServo1 = getServoWithFallback(hardwareMap, "turret", "turret1", "turretleft", "turretLeft");
        turretServo2 = getServoWithFallback(hardwareMap, "turret2", "turretright", "turretRight");
        hoodServo = getServoWithFallback(hardwareMap, "hood");

        if (turretServo1 != null) turretServo1.setDirection(Servo.Direction.FORWARD);
        if (turretServo2 != null) turretServo2.setDirection(Servo.Direction.FORWARD);

        resetPID();
        timer.reset();
    }

    public void resetPID() {
        integral = 0;
        lastError = 0;
        lastDerivative = 0;
        pidOutput = 0;
        ffRate = 0;
    }

    public void setPID(double p, double i, double d) {
        P = kP = p;
        I = kI = i;
        D = kD = d;
    }

    public void setP(double p) { P = kP = p; }
    public void setI(double i) { I = kI = i; }
    public void setD(double d) { D = kD = d; }

    public double getP() { return (P != kP) ? P : kP; }
    public double getI() { return (I != kI) ? I : kI; }
    public double getD() { return (D != kD) ? D : kD; }

    public double getkP() { return getP(); }
    public double getkI() { return getI(); }
    public double getkD() { return getD(); }

    private Servo getServoWithFallback(HardwareMap hwMap, String... names) {
        for (String name : names) {
            try {
                Servo servo = hwMap.get(Servo.class, name);
                if (servo != null) return servo;
            } catch (Exception ignored) {}
        }
        return null;
    }

    public void setFireControl(BioBuzzFireControl fireControl) {
        this.fireControl = fireControl;
    }

    public void update() {
        update(null);
    }

    public void update(BioBuzzFireControl.Solution providedSolution) {
        if (turretServo1 == null && turretServo2 == null && hoodServo == null) return;

        double dt = timer.seconds();
        timer.reset();

        if (follower == null) return;
        Pose p = follower.pose();
        if (p == null || !Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(p.heading())) return;
        double x = p.x(), y = p.y(), h = p.heading();

        // 1. Live velocity estimation from Pedro Pathing odometry (never skips commanding the turret)
        if (!haveLast) {
            lastX = x; lastY = y; lastH = h;
            haveLast = true;
            omega = vx = vy = 0;
        } else if (dt >= 0.0005 && dt < 0.1) {
            double dh = AngleUnit.normalizeRadians(h - lastH);
            omega = omega + OMEGA_ALPHA * (dh / dt - omega);
            vx = vx + VEL_ALPHA * ((x - lastX) / dt - vx);
            vy = vy + VEL_ALPHA * ((y - lastY) / dt - vy);
            lastX = x; lastY = y; lastH = h;
        } else if (dt >= 0.1) {
            omega = vx = vy = 0;
            lastX = x; lastY = y; lastH = h;
        }

        // 2. Feeder and loop delay compensation: aim from projected robot pose
        double latencySeconds = Math.max(0.0, BioBuzzFireControl.LOOP_AND_FEEDER_LATENCY_SECONDS);
        double hp = h + omega * latencySeconds;
        double xp = x + vx * latencySeconds;
        double yp = y + vy * latencySeconds;

        double gx = (goalSelector != null ? goalSelector.x() : BioBuzzGoalSelector.RED_HIVE_X_INCHES) - xp;
        double gy = (goalSelector != null ? goalSelector.y() : BioBuzzGoalSelector.UPPER_CELL_Y_INCHES) - yp;

        // 3. Turret feedforward rate countering robot rotation (-omega) and translation
        double r2 = gx * gx + gy * gy;
        double bearingRate = (r2 > 1.0) ? (gy * vx - gx * vy) / r2 : 0.0;
        ffRate = TURRET_SIGN * Math.toDegrees(bearingRate - omega);

        double targetFieldHeading = Math.atan2(gy, gx);

        BioBuzzFireControl.Solution activeSolution = providedSolution;

        if (activeSolution != null && activeSolution.isValid()) {
            targetFieldHeading = activeSolution.fieldHeadingRadians();
            targetHoodPos = activeSolution.hoodPosition();
        } else if (activeSolution == null && fireControl != null) {
            // Solve virtual goal iteratively (2-3 passes inside BioBuzzFireControl)
            activeSolution = fireControl.calculate(
                    new Pose(x, y, h), dt, goalSelector != null ? goalSelector.x() : BioBuzzGoalSelector.RED_HIVE_X_INCHES,
                    goalSelector != null ? goalSelector.y() : BioBuzzGoalSelector.UPPER_CELL_Y_INCHES, 0.0, 0.0
            );
            if (activeSolution.isValid()) {
                targetFieldHeading = activeSolution.fieldHeadingRadians();
                targetHoodPos = activeSolution.hoodPosition();
            }
        }

        // Dynamically update the hood servo position from the fire control solution (offset already applied in ShotLUT)
        if (hoodServo != null && activeSolution != null && activeSolution.isValid()) {
            hoodServo.setPosition(Range.clip(targetHoodPos, 0.0, 1.0));
        }

        double relDeg = Math.toDegrees(AngleUnit.normalizeRadians(targetFieldHeading - hp));
        desiredDeg = AngleUnit.normalizeDegrees(TURRET_SIGN * (relDeg - ZERO_OFFSET_DEG));

        // Equivalent 360-degree angle within [MIN_DEG, MAX_DEG] closest to current position
        targetDeg = Double.NaN;
        double bestDist = Double.MAX_VALUE;
        for (int k = -2; k <= 2; k++) {
            double cand = desiredDeg + 360.0 * k;
            if (cand < MIN_DEG || cand > MAX_DEG) continue;
            double dist = Math.abs(cand - currentDeg);
            if (dist < bestDist) {
                bestDist = dist;
                targetDeg = cand;
            }
        }
        if (Double.isNaN(targetDeg)) {
            targetDeg = Range.clip(desiredDeg, MIN_DEG, MAX_DEG);
            ffRate = 0;
        }

        // Synchronize and retrieve active PID gains
        double activeP = getP();
        double activeI = getI();
        double activeD = getD();

        if (activeP == 0 && activeI == 0 && activeD == 0) {
            // Direct position assignment fallback if PID gains are all zero
            currentDeg = targetDeg;
            pidOutput = 0;
        } else {
            double dtSeconds = Math.min(dt, 0.1);
            errorDeg = AngleUnit.normalizeDegrees(targetDeg - currentDeg);

            if (dtSeconds > 0) {
                double rawErrorChange = errorDeg - lastError;
                double normErrorChange = AngleUnit.normalizeDegrees(rawErrorChange);

                integral += errorDeg * dtSeconds;
                integral = Range.clip(integral, -MAX_INTEGRAL, MAX_INTEGRAL);

                lastDerivative = normErrorChange / dtSeconds;
            } else {
                lastDerivative = 0;
            }
            lastError = errorDeg;

            pidOutput = activeP * errorDeg + activeI * integral + activeD * lastDerivative;

            // Combine PID output with turret rotation feedforward (ffRate)
            currentDeg = Range.clip(currentDeg + (pidOutput + ffRate) * dtSeconds, MIN_DEG, MAX_DEG);
        }

        // Interpolate position using the multi-point 360-degree calibration lookup table.
        Double lutPos = SERVO_LUT.get(currentDeg);
        servoPos = (lutPos != null) ? lutPos : SERVO_CENTER_POS;
        servoPos = Range.clip(servoPos, 0.0, 1.0);

        // Command active turret servos
        if (turretServo1 != null) {
            turretServo1.setPosition(servoPos);
        }
        if (turretServo2 != null) {
            turretServo2.setPosition(servoPos);
        }
    }

    public double getCurrentDeg() { return currentDeg; }
    public double getDesiredDeg() { return desiredDeg; }
    public double getTargetDeg()  { return targetDeg; }
    public double getErrorDeg()   { return targetDeg - currentDeg; }
    public double getPidOutput()  { return pidOutput; }
    public double getServoPosition() { return servoPos; }
    public double getIntegral()   { return integral; }
    public double getDerivative() { return lastDerivative; }
    public double getFeedforwardDegPerSec() { return ffRate; }
    public double getHoodPosition() { return targetHoodPos; }
}

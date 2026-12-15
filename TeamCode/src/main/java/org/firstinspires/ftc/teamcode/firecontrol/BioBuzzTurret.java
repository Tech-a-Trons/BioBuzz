/*
 * BioBuzzTurret.java - Dual-Servo Turret tracker integrated with BioBuzz Fire Control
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
 * Tracks a field-relative goal direction and commands the paired positional turret servos
 * using a PID control loop with tunable P, I, and D parameters and multi-point LUT calibration.
 */
public class BioBuzzTurret {
    // Configurable PID gains for turret tracking
    public static double P = 30.0; // Proportional gain
    public static double I = 0.0;  // Integral gain
    public static double D = 0.5;  // Derivative gain

    // Aliases for kP, kI, kD naming convention
    public static double kP = P;
    public static double kI = I;
    public static double kD = D;
    public static double MAX_INTEGRAL = 50.0; // Anti-windup limit for integral term

    // Calibration: relative turret angle -> servo position
    // -90 deg -> 0.13, -45 deg -> 0.33, 0 deg -> 0.53, +45 deg -> 0.69, +90 deg -> 0.93.
    public static final double MIN_DEG = -90.0, MAX_DEG = 90.0; // Safe turret travel limits
    public static final double SERVO_MIN_POS = 0.13; // Servo command at MIN_DEG (-90 deg)
    public static final double SERVO_CENTER_POS = 0.53; // Servo command when aimed straight forward (0 deg)
    public static final double SERVO_MAX_POS = 0.93; // Servo command at MAX_DEG (+90 deg)

    private static final InterpolatingDoubleTreeMap SERVO_LUT = new InterpolatingDoubleTreeMap();
    static {
        SERVO_LUT.put(-90.0, 0.13);
        SERVO_LUT.put(-45.0, 0.33);
        SERVO_LUT.put(0.0, 0.53);
        SERVO_LUT.put(45.0, 0.69);
        SERVO_LUT.put(90.0, 0.93);
    }

    public static final double TURRET_SIGN = -1; // Flip between -1 and +1 if tracking direction is reversed
    public static final double ZERO_OFFSET_DEG = 0; // Corrects turret-forward alignment
    public static final double LATENCY_S = 0.07; // Pose prediction time in seconds
    public static final double OMEGA_ALPHA = 0.4; // Heading-rate filter (0..1)
    public static final double VEL_ALPHA = 0.4; // X/Y velocity filter (0..1)

    private Servo turretServo1;
    private Servo turretServo2;
    private Follower follower;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFireControl fireControl;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean haveLast = false;
    private double lastX, lastY, lastH;
    private double omega = 0, vx = 0, vy = 0;

    private double desiredDeg = 0;
    private double currentDeg = 0;
    private double targetDeg = 0;

    // Internal PID state
    private double integral = 0;
    private double lastError = 0;
    private double lastDerivative = 0;
    private double pidOutput = 0;

    public void init(HardwareMap hardwareMap, Follower follower, BioBuzzGoalSelector goalSelector) {
        this.follower = follower;
        this.goalSelector = goalSelector;
        this.fireControl = new BioBuzzFireControl();

        turretServo1 = getServoWithFallback(hardwareMap, "turret1", "turretleft", "turretLeft");
        turretServo2 = getServoWithFallback(hardwareMap, "turret2", "turretright", "turretRight");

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
        if (turretServo1 == null && turretServo2 == null) return;

        double dt = timer.seconds();
        if (haveLast && dt < 0.002) return;
        timer.reset();

        Pose p = follower.pose();
        double x = p.x(), y = p.y(), h = p.heading();

        if (haveLast && dt < 0.1) {
            double dh = AngleUnit.normalizeRadians(h - lastH);
            omega = omega + OMEGA_ALPHA * (dh / dt - omega);
            vx = vx + VEL_ALPHA * ((x - lastX) / dt - vx);
            vy = vy + VEL_ALPHA * ((y - lastY) / dt - vy);
        }
        lastX = x; lastY = y; lastH = h;
        haveLast = true;

        // Aim from the robot pose projected forward by the turret/control latency.
        double hp = h + omega * LATENCY_S;
        double xp = x + vx * LATENCY_S;
        double yp = y + vy * LATENCY_S;

        if (goalSelector != null) goalSelector.update(y);
        double gx = (goalSelector != null ? goalSelector.x() : 58.0) - xp;
        double gy = (goalSelector != null ? goalSelector.y() : 82.0) - yp;

        double targetFieldHeading = Math.atan2(gy, gx);

        if (providedSolution != null && providedSolution.isValid()) {
            targetFieldHeading = providedSolution.fieldHeadingRadians();
        } else if (providedSolution == null && fireControl != null) {
            BioBuzzFireControl.Solution solution = fireControl.calculate(
                    new Pose(xp, yp, hp), dt, goalSelector != null ? goalSelector.x() : 58.0, goalSelector != null ? goalSelector.y() : 82.0, 0.0, 0.0
            );
            if (solution.isValid()) {
                targetFieldHeading = solution.fieldHeadingRadians();
            }
        }

        double relDeg = Math.toDegrees(AngleUnit.normalizeRadians(targetFieldHeading - hp));
        desiredDeg = AngleUnit.normalizeDegrees(TURRET_SIGN * (relDeg - ZERO_OFFSET_DEG));
        targetDeg = Range.clip(desiredDeg, MIN_DEG, MAX_DEG);

        // Synchronize and retrieve active PID gains
        double activeP = getP();
        double activeI = getI();
        double activeD = getD();
        P = kP = activeP;
        I = kI = activeI;
        D = kD = activeD;

        if (activeP == 0 && activeI == 0 && activeD == 0) {
            // Direct position assignment fallback if PID gains are all zero
            currentDeg = targetDeg;
            pidOutput = 0;
        } else {
            double dtSeconds = Math.min(dt, 0.1);
            double error = AngleUnit.normalizeDegrees(targetDeg - currentDeg);

            if (dtSeconds > 0) {
                double rawErrorChange = error - lastError;
                double normErrorChange = AngleUnit.normalizeDegrees(rawErrorChange);

                integral += error * dtSeconds;
                integral = Range.clip(integral, -MAX_INTEGRAL, MAX_INTEGRAL);

                lastDerivative = normErrorChange / dtSeconds;
            } else {
                lastDerivative = 0;
            }
            lastError = error;

            pidOutput = activeP * error + activeI * integral + activeD * lastDerivative;
            currentDeg = Range.clip(currentDeg + pidOutput * dtSeconds, MIN_DEG, MAX_DEG);
        }

        // Interpolate position using the multi-point calibration lookup table.
        Double lutPos = SERVO_LUT.get(currentDeg);
        double servoPos = (lutPos != null) ? lutPos : SERVO_CENTER_POS;
        servoPos = Range.clip(servoPos, SERVO_MIN_POS, SERVO_MAX_POS);

        // Match TurretTuner: both servos use FORWARD direction and receive
        // the same commanded position so the paired mechanism stays synchronized.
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
    public double getIntegral()   { return integral; }
    public double getDerivative() { return lastDerivative; }
}

package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Points the turret at the nearer goal using Pedro pose. The servos do their own position control. */
public class BioBuzzTurret {

    // Measured travel is about 340 degrees: -180 to +160 around center (servo 0.00 to 1.00).
    public static final double MIN_DEG = -180.0, MAX_DEG = 158.0;

    // Turret degrees -> servo position. 0 = front, negative = left, positive = right.
    private static final InterpolatingDoubleTreeMap SERVO_LUT = new InterpolatingDoubleTreeMap();
    static {
        SERVO_LUT.put(-180.0, 0.01);
        SERVO_LUT.put(-90.0,  0.27);
        SERVO_LUT.put(-45.0,  0.41);
        SERVO_LUT.put(0.0,    0.53);
        SERVO_LUT.put(45.0,   0.67);
        SERVO_LUT.put(90.0,   0.8);
        SERVO_LUT.put(158,  1.00);
        SERVO_LUT.put(180,  1.00+0.06);// the servo runs out here, not at 180
    }

    public static double TURRET_SIGN = -1.0;      // flip if it turns the wrong way
    public static double ZERO_OFFSET_DEG = 0.0;   // trim if it is always off to one side
    public static double BACK_HYSTERESIS_DEG = 20.0; // how far past a limit before swinging across
    // Applied after a wrap: added on the positive side, subtracted on the negative side.
    // Positive value = turn farther in the direction it swung; negative = not as far.
    public static double WRAP_OFFSET_DEG = 0.0;
    public static double WRAP_OFFSET_SIGN = 1.0; // set to -1 to swap which side adds and subtracts
    public static boolean USE_FIRE_CONTROL_HEADING = false; // true = lead the shot while moving

    private Servo turretServo1, turretServo2, hoodServo;
    private Follower follower;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFireControl fireControl;
    private final ElapsedTime timer = new ElapsedTime();

    private double targetDeg = 0;
    private double servoPos = 0.53;
    private double hoodPos = 0;
    private boolean onTarget = false;
    private boolean wrapped = false; // already swung across for this pass through the dead zone
    private int wrapSide = 0; // side of the last swing: +1, -1, or 0 before any wrap

    // Nearer-goal switching
    private static final double FIELD = 141.5, SWITCH_MARGIN = 3.0;
    private boolean highSide = false; // true = aiming at the goal in the high-y half
    private double goalX, goalY;

    public void init(HardwareMap hardwareMap, Follower follower, BioBuzzGoalSelector goalSelector) {
        this.follower = follower;
        this.goalSelector = goalSelector;
        this.fireControl = new BioBuzzFireControl();

        turretServo1 = getServo(hardwareMap, "turret", "turret1", "turretleft", "turretLeft");
        turretServo2 = getServo(hardwareMap, "turret2", "turretright", "turretRight");
        hoodServo = getServo(hardwareMap, "hood");

        targetDeg = 0;
        wrapped = false;
        wrapSide = 0;
        Pose start = follower.pose();
        highSide = start != null && start.y() > FIELD / 2;
        timer.reset();
    }

    private Servo getServo(HardwareMap hardwareMap, String... names) {
        for (String name : names) {
            Servo servo = hardwareMap.tryGet(Servo.class, name);
            if (servo != null) return servo;
        }
        return null;
    }

    public void setFireControl(BioBuzzFireControl fireControl) {
        this.fireControl = fireControl;
    }

    public void update() {
        update(null);
    }

    public void update(BioBuzzFireControl.Solution solution) {
        double dt = timer.seconds();
        timer.reset();

        if (follower == null) return;
        Pose p = follower.pose();
        if (p == null || !Double.isFinite(p.x()) || !Double.isFinite(p.y())
                || !Double.isFinite(p.heading())) return;

        // Switch goals only once clearly past midfield, so it doesn't flicker
        if (p.y() > FIELD / 2 + SWITCH_MARGIN) highSide = true;
        else if (p.y() < FIELD / 2 - SWITCH_MARGIN) highSide = false;

        double cellY = BioBuzzGoalSelector.UPPER_CELL_Y_INCHES;
        goalX = goalSelector != null ? goalSelector.x() : BioBuzzGoalSelector.RED_HIVE_X_INCHES;
        goalY = highSide ? Math.max(cellY, FIELD - cellY) : Math.min(cellY, FIELD - cellY);

        if (solution == null && fireControl != null) {
            solution = fireControl.calculate(p, dt, goalX, goalY, 0.0, 0.0);
        }

        double fieldHeading = Math.atan2(goalY - p.y(), goalX - p.x());

        if (solution != null && solution.isValid()) {
            hoodPos = Range.clip(solution.hoodPosition(), 0.0, 1.0);
            if (hoodServo != null) hoodServo.setPosition(hoodPos);
            if (USE_FIRE_CONTROL_HEADING) fieldHeading = solution.fieldHeadingRadians();
        }

        double relativeDeg = Math.toDegrees(
                AngleUnit.normalizeRadians(fieldHeading - p.heading()));
        double wanted = AngleUnit.normalizeDegrees(TURRET_SIGN * relativeDeg + ZERO_OFFSET_DEG);

        onTarget = wanted >= MIN_DEG && wanted <= MAX_DEG;
        if (onTarget) {
            targetDeg = wanted;
            wrapped = false;
        } else if (!wrapped) {
            // Passed a limit: swing straight to the other end and wait there for the goal
            boolean nearMax = targetDeg > (MIN_DEG + MAX_DEG) / 2;
            double past = nearMax ? (wanted - MAX_DEG + 360) % 360 : (MIN_DEG - wanted + 360) % 360;
            if (past > BACK_HYSTERESIS_DEG) {
                targetDeg = nearMax ? MIN_DEG : MAX_DEG;
                wrapped = true;
                wrapSide = nearMax ? -1 : 1;
            } else {
                targetDeg = nearMax ? MAX_DEG : MIN_DEG;
            }
        }

        double commandDeg = Range.clip(targetDeg + wrapSide * WRAP_OFFSET_SIGN * WRAP_OFFSET_DEG, MIN_DEG, MAX_DEG);
        servoPos = Range.clip(SERVO_LUT.get(commandDeg), 0.0, 1.0);

        if (turretServo1 != null) turretServo1.setPosition(servoPos);
        if (turretServo2 != null) turretServo2.setPosition(servoPos);
    }

    public double getGoalX()         { return goalX; }
    public double getGoalY()         { return goalY; }
    public double getTargetDeg()     { return targetDeg; }
    public double getServoPosition() { return servoPos; }
    public double getHoodPosition()  { return hoodPos; }
    public int getWrapSide()         { return wrapSide; }
    public boolean isOnTarget()      { return onTarget; } // false while the goal is in the dead zone

    // Kept so existing OpModes still compile. There is no PID, so these have no effect.
    public static double P, I, D, kP, kI, kD, MAX_INTEGRAL;
    public static double OMEGA_ALPHA, VEL_ALPHA;
    public static final double SERVO_MIN_POS = 0.00, SERVO_CENTER_POS = 0.53, SERVO_MAX_POS = 1.00;

    public void resetPID() {}
    public void setPID(double p, double i, double d) {}
    public void setP(double p) {}
    public void setI(double i) {}
    public void setD(double d) {}
    public double getP()  { return 0; }
    public double getI()  { return 0; }
    public double getD()  { return 0; }
    public double getkP() { return 0; }
    public double getkI() { return 0; }
    public double getkD() { return 0; }

    public double getCurrentDeg() { return targetDeg; } // commanded angle, not measured
    public double getDesiredDeg() { return targetDeg; }
    public double getErrorDeg()   { return 0; }
    public double getPidOutput()  { return 0; }
    public double getIntegral()   { return 0; }
    public double getDerivative() { return 0; }
    public double getFeedforwardDegPerSec() { return 0; }
}
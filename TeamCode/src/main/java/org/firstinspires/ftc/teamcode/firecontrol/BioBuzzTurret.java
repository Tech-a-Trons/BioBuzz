package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Points the turret at the goal using Pedro pose. The servos do their own position control. */
public class BioBuzzTurret {

    // Turret degrees -> servo position. 0 = front, negative = left, positive = right.
    private static final InterpolatingDoubleTreeMap SERVO_LUT = new InterpolatingDoubleTreeMap();
    static {
        SERVO_LUT.put(-180.0, 0.00-0.03);
        SERVO_LUT.put(-90.0,  0.26-0.03);
        SERVO_LUT.put(-45.0,  0.40-0.03);
        SERVO_LUT.put(0.0,    0.53-0.03);
        SERVO_LUT.put(45.0,   0.66-0.03);
        SERVO_LUT.put(90.0,   0.79-0.03);
        SERVO_LUT.put(180.0,  1.00-0.03); // was 0.00, which broke everything between 90 and 180
    }

    public static double TURRET_SIGN = -1.0;      // flip if it turns the wrong way
    public static double ZERO_OFFSET_DEG = 0.0;   // trim if it is always off to one side
    public static double BACK_HYSTERESIS_DEG = 10.0; // stops flipping back and forth behind the robot
    public static boolean USE_FIRE_CONTROL_HEADING = false; // true = lead the shot while moving

    private Servo turretServo1, turretServo2, hoodServo;
    private Follower follower;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFireControl fireControl;
    private final ElapsedTime timer = new ElapsedTime();

    private double targetDeg = 0;
    private double servoPos = 0.53;
    private double hoodPos = 0;

    public void init(HardwareMap hardwareMap, Follower follower, BioBuzzGoalSelector goalSelector) {
        this.follower = follower;
        this.goalSelector = goalSelector;
        this.fireControl = new BioBuzzFireControl();

        turretServo1 = getServo(hardwareMap, "turret", "turret1", "turretleft", "turretLeft");
        turretServo2 = getServo(hardwareMap, "turret2", "turretright", "turretRight");
        hoodServo = getServo(hardwareMap, "hood");

        targetDeg = 0;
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

        double goalX = goalSelector != null ? goalSelector.x() : BioBuzzGoalSelector.RED_HIVE_X_INCHES;
        double goalY = goalSelector != null ? goalSelector.y() : BioBuzzGoalSelector.UPPER_CELL_Y_INCHES;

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

        // Just past straight back: hold at the end instead of spinning all the way around
        boolean crossedBack = wanted * targetDeg < 0
                && Math.abs(wanted) > 180 - BACK_HYSTERESIS_DEG
                && Math.abs(targetDeg) > 90;
        targetDeg = crossedBack ? Math.copySign(180, targetDeg) : wanted;

        servoPos = Range.clip(SERVO_LUT.get(targetDeg), 0.0, 1.0);

        if (turretServo1 != null) turretServo1.setPosition(servoPos);
        if (turretServo2 != null) turretServo2.setPosition(servoPos);
    }

    public double getTargetDeg()     { return targetDeg; }
    public double getServoPosition() { return servoPos; }
    public double getHoodPosition()  { return hoodPos; }

    // Kept so existing OpModes still compile. There is no PID, so these have no effect.
    public static double P, I, D, kP, kI, kD, MAX_INTEGRAL;
    public static double OMEGA_ALPHA, VEL_ALPHA;
    public static final double MIN_DEG = -180.0, MAX_DEG = 180.0;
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
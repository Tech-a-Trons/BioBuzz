package org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import dev.nextftc.robot.Mechanism;

/**
 * Two-motor flywheel shooter, feedforward + proportional velocity control (deg/sec).
 * "outtakeleft"  = commanded motor, the only one whose encoder is read.
 * "outtakeright" = follower, just gets the same computed power as the left.
 *
 * Target RPM comes from distance to the goal (tuned at 12.6 V), then is battery-voltage
 * compensated: every +0.02 V lowers the target by 10 RPM (-500 RPM per volt).
 */
public class FlywheelShooter implements Mechanism {
    // ---- tuned constants (units in deg/sec) ----
    private static final double kS = 0.1;
    private static final double kV = 0.000027;
    private static final double kP = 0.000089;

    // Goal positions, field coords (inches), (144,144) = top-right
    private static final double[][] GOALS = {
            {57.26, 59.94},  // bottom-left
            {57.65, 86.69},  // top-left
            {83.53, 83.10},  // top-right
            {83.62, 52.67}   // bottom-right
    };
    private static final double FIELD_MID = 72.0;

    // rpm = RPM_PER_INCH * distanceToGoal + RPM_AT_ZERO (fit from 1010 @ 51.95", 970 @ 36.94")
    private static final double RPM_PER_INCH = 2.66667;
    private static final double RPM_AT_ZERO = 871.49; 
    private static final double MIN_RPM = 800;   // placeholder - set to your safe limits
    private static final double MAX_RPM = 1150;

    private static final double DEFAULT_RPM = 1050;
    private static final double DEG_PER_SEC_PER_RPM = 6.0;

    // TEMP TEST: false = ignore distance, use fixed DEFAULT_RPM (1010) + voltage compensation only.
    // Set back to true to restore distance-based RPM.
    private static final boolean USE_DISTANCE = true;

    // ---- battery voltage compensation ----
    // The distance fit above is "perfect" at REF_VOLTAGE. Every +0.02 V lowers RPM by 10.
    private static final double REF_VOLTAGE = 12.6;
    private static final double RPM_PER_VOLT = -30;        // -10 RPM / 0.02 V
    private static final double VOLTAGE_READ_PERIOD = 1; // seconds between sensor reads
    // Final clamp after voltage compensation (wider than MIN/MAX_RPM so compensation isn't
    // cancelled at the edges of the distance range). Adjust to your safe limits.
    private static final double ABS_MIN_RPM = 850;
    private static final double ABS_MAX_RPM = 1150;

    // Multiplies the encoder's deg/sec reading so it matches the real flywheel speed.
    // Calibrate: set kP = 0, hold the trigger until it settles, read Current RPM,
    // then VELOCITY_SCALE = 1380 / (that reading). Restore kP afterwards.
    private static final double VELOCITY_SCALE = 1.0;

    // Direction of each motor. If the right motor fights the left, flip RIGHT_SIGN.
    private static final double LEFT_SIGN = -1;
    private static final double RIGHT_SIGN = -1;

    private DcMotorEx motorLeft;   // commanded + encoder
    private DcMotorEx motorRight;  // follower
    private Follower follower;
    private boolean enabled = false;
    private double lastWritten = 2;

    private VoltageSensor voltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double voltage = REF_VOLTAGE;

    private double targetRpm = DEFAULT_RPM, currentRpm = 0, rawDegPerSec = 0, power = 0;

    public void init(HardwareMap hardwareMap, Follower follower, GoalSelector goal) {
        this.follower = follower;

        motorLeft = hardwareMap.get(DcMotorEx.class, "outtakeleft");
        motorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Right motor never uses its encoder; it only mirrors the left's power.
        motorRight = hardwareMap.get(DcMotorEx.class, "outtakeright");

        motorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        voltage = voltageSensor.getVoltage();
        voltageTimer.reset();
    }

    public Command setSpinning(boolean on) {
        return instant(() -> enabled = on);
    }

    /** Distance (in) from the robot to the goal in its own quadrant. */
    private double distanceToGoal(Pose p) {
        int idx;
        if (p.x() < FIELD_MID) idx = (p.y() < FIELD_MID) ? 0 : 1;  // left half
        else                   idx = (p.y() < FIELD_MID) ? 3 : 2;  // right half
        return Math.hypot(GOALS[idx][0] - p.x(), GOALS[idx][1] - p.y());
    }

    /** RPM offset for the current battery voltage (0 at 12.6 V, -10 per +0.02 V). */
    private double voltageOffsetRpm() {
        // Voltage reads are slow-ish, so only sample a few times per second.
        if (voltageSensor != null && voltageTimer.seconds() > VOLTAGE_READ_PERIOD) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        return (voltage - REF_VOLTAGE) * RPM_PER_VOLT;
    }

    private ShooterLeds leds;
    public void setLeds(ShooterLeds leds) { this.leds = leds; }

    @Override
    public void periodic() {
        Mechanism.super.periodic();
        update();
        if (leds != null) leds.update();
    }

    private void update() {
        if (motorLeft == null || motorRight == null) return;

        rawDegPerSec = motorLeft.getVelocity(AngleUnit.DEGREES) * VELOCITY_SCALE;
        double currentDegPerSec = Math.abs(rawDegPerSec);
        currentRpm = currentDegPerSec / DEG_PER_SEC_PER_RPM;

        if (!enabled) {
            power = 0;
            write(0);
            return;
        }

        // Step 1: voltage check - fixed 1010 RPM baseline, shifted for the battery voltage.
        double rpm = DEFAULT_RPM + voltageOffsetRpm();

        // Step 2: distance check - applied after voltage, as an adjustment relative to the
        // 1010 RPM baseline (the distance fit gives exactly 1010 at 51.95").
        Pose pose = follower == null ? null : follower.pose();
        if (USE_DISTANCE && pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())) {
            double distanceRpm = Range.clip(RPM_PER_INCH * distanceToGoal(pose) + RPM_AT_ZERO,
                    MIN_RPM, MAX_RPM);
            rpm += distanceRpm - DEFAULT_RPM;
        }

        targetRpm = Range.clip(rpm, ABS_MIN_RPM, ABS_MAX_RPM) - 120;

        double targetDegPerSec = targetRpm * DEG_PER_SEC_PER_RPM;
        double error = targetDegPerSec  - currentDegPerSec;
        power = Range.clip(kS + kV * targetDegPerSec + kP * error, 0, 1);
        write(power);
    }

    /** p is the unsigned shooter power (0..1); each motor applies its own direction. */
    private void write(double p) {
        if (Math.abs(p - lastWritten) > 0.002 || (p == 0 && lastWritten != 0)) {
            motorLeft.setPower(LEFT_SIGN * p);
            motorRight.setPower(RIGHT_SIGN * p);
            lastWritten = p;
        }
    }

    public boolean isSpinning()   { return enabled; }
    public boolean atSpeed()      { return enabled && Math.abs(targetRpm - currentRpm) < 0.10 * targetRpm; }
    public double getTargetRpm()  { return targetRpm; }
    public double getCurrentRpm() { return currentRpm; }
    public double getRawVelocity(){ return rawDegPerSec; }
    public double getPower()      { return power; }
    public double getVoltage()    { return voltage; }
}
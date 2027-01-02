package org.firstinspires.ftc.teamcode.Season.Subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.firecontrol.NewShooterLeds;
import org.firstinspires.ftc.teamcode.firecontrol.VoltageCompensation;

/** Calibration, hardware and shooter control shared between OpModes. */
public class BioBuzzCommon {

    // ---------------- Shooter calibration (red side) ----------------
    // Calibration shots: field position, RPM and battery volts from one sheet reading, hood
    public static final double WALL_X = 58.0, WALL_Y = 8.0, WALL_SHOT_RPM = 3055+270, WALL_SHOT_VOLTS = 13.31, WALL_SHOT_HOOD = 0.137 - 0.06 + 0.13;
    public static final double CLOSE_X = 59.0, CLOSE_Y = 22, CLOSE_SHOT_RPM = 3154+270, CLOSE_SHOT_VOLTS = 12.36, CLOSE_SHOT_HOOD = 0.091 - 0.06 + 0.09;
    public static final double CLOSEST_X = 58.16, CLOSEST_Y = 29, CLOSEST_SHOT_RPM = 3115+270, CLOSEST_SHOT_VOLTS = 12.18, CLOSEST_SHOT_HOOD = 0.035 - 0.06 + 0.09;

    // Voltage compensation: RPM = SHOT_RPM + RPM_PER_VOLT * (volts - SHOT_VOLTS)
    public static final double WALL_RPM_PER_VOLT = -104.4;    // 3 shots
    public static final double CLOSE_RPM_PER_VOLT = -111.9;   // 9 shots
    public static final double CLOSEST_RPM_PER_VOLT = -261.2; // 8 shots

    public static final double KP = 0.00024;
    public static final double HOOD_MIN = 0.0, HOOD_MAX = 0.29;

    // Hood assist: moves the hood while the flywheel is off its target speed
    public static final double HOOD_PER_RPM = 0;             // off until the encoder reads; then try 0.0004
    public static final double ASSIST_DEADBAND_RPM = 20;     // ignore small speed noise
    public static final double MAX_HOOD_ASSIST = 0.03;
    public static final double SETTLED_ERROR_RPM = 0;        // target minus current on a good, settled shot

    // ---------------- Mechanisms ----------------
    public static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.15;
    public static final double RAMP_DOWN = 0.0, RAMP_UP = 1.0;

    // The ramp cannot be raised inside these: {minX, maxX, minY, maxY}
    private static final double[][] FLOWER_ZONES = {
            {0, 29, 34, 61},             // left
            {34, 61, 112.5, 141.5},      // top
            {112.5, 141.5, 80.5, 107.5}, // right
            {80.5, 107.5, 0, 29}         // bottom
    };

    // ---------------- Hardware ----------------
    public final BioBuzzGoalSelector goal;
    public final BioBuzzFlywheelShooter shooter;
    public final BioBuzzTurret turret;
    private final NewShooterLeds leds;
    private final VoltageSensor battery;
    private final DcMotor intake, transfer;
    private final Servo ramp, gate, hood;

    // ---------------- State ----------------
    /** Per-shot adjustments, set by the OpMode before each shot. */
    public double rpmTrim = 0, hoodTrim = 0;
    private final double wallDist, closeDist, closestDist;
    private boolean spinRequested = false, lastSpin = false;
    private double spinVolts, shooterScale;

    public BioBuzzCommon(HardwareMap hardwareMap, Follower follower) {
        goal = new BioBuzzGoalSelector();
        goal.setAlliance("RED"); // the calibration spots above are red side

        // Measure the calibration distances against the goal used from that side
        goal.update(WALL_Y);
        wallDist = Math.hypot(goal.x() - WALL_X, goal.y() - WALL_Y);
        closeDist = Math.hypot(goal.x() - CLOSE_X, goal.y() - CLOSE_Y);
        closestDist = Math.hypot(goal.x() - CLOSEST_X, goal.y() - CLOSEST_Y);

        shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goal);
        leds = new NewShooterLeds();
        leds.init(hardwareMap, shooter);
        turret = new BioBuzzTurret();
        turret.init(hardwareMap, follower, goal);
        turret.setFireControl(null); // aim only: the hood is controlled here

        intake = hardwareMap.tryGet(DcMotor.class, "intake");
        transfer = hardwareMap.tryGet(DcMotor.class, "transfer");
        if (transfer != null) transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        ramp = hardwareMap.tryGet(Servo.class, "ramp");
        gate = hardwareMap.tryGet(Servo.class, "gate");
        hood = hardwareMap.tryGet(Servo.class, "hood");

        battery = hardwareMap.voltageSensor.iterator().next();
        spinVolts = battery.getVoltage();
        shooterScale = VoltageCompensation.rpmScale(spinVolts);
    }

    // ---------------- Shooter ----------------

    /** Voltage is read once per spin-up, before the motors load the battery. */
    public void startSpin() {
        if (!spinRequested) spinVolts = battery.getVoltage();
        spinRequested = true;
    }

    public void stopSpin() {
        spinRequested = false;
    }

    /** Call every loop: distance and voltage set the RPM and hood. */
    public void updateShooter(Pose pose) {
        double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());

        double targetRpm = fitByDistance(distance,
                rpmAtVolts(spinVolts, WALL_SHOT_RPM, WALL_SHOT_VOLTS, WALL_RPM_PER_VOLT),
                rpmAtVolts(spinVolts, CLOSE_SHOT_RPM, CLOSE_SHOT_VOLTS, CLOSE_RPM_PER_VOLT),
                rpmAtVolts(spinVolts, CLOSEST_SHOT_RPM, CLOSEST_SHOT_VOLTS, CLOSEST_RPM_PER_VOLT));
        targetRpm = Range.clip(targetRpm + rpmTrim, 200, 6000);

        double hoodPos = Range.clip(
                fitByDistance(distance, WALL_SHOT_HOOD, CLOSE_SHOT_HOOD, CLOSEST_SHOT_HOOD) + hoodTrim,
                HOOD_MIN, HOOD_MAX);

        shooter.setKp(KP);
        // Undo the scale the shooter applied last loop, so its final target equals targetRpm
        double command = targetRpm / shooterScale;
        shooter.setManualTargetRpm(command);
        if (spinRequested != lastSpin) {
            shooter.setSpinning(spinRequested).schedule();
            lastSpin = spinRequested;
        }
        shooter.update();

        double applied = shooter.getTargetRpm();
        if (spinRequested && applied > 0) shooterScale = Range.clip(applied / command, 0.8, 1.2);

        // Too slow: flatten the hood (higher value). Too fast: steepen it.
        if (spinRequested) {
            double shortfall = shooter.getTargetRpm() - shooter.getCurrentRpm() - SETTLED_ERROR_RPM;
            double excess = Math.max(0, Math.abs(shortfall) - ASSIST_DEADBAND_RPM);
            double assist = Range.clip(Math.signum(shortfall) * excess * HOOD_PER_RPM,
                    -MAX_HOOD_ASSIST, MAX_HOOD_ASSIST);
            hoodPos = Range.clip(hoodPos + assist, HOOD_MIN, HOOD_MAX);
        }

        if (hood != null) hood.setPosition(hoodPos);
        leds.update();
    }

    /** True once the flywheel is spinning and within 5% of its target. */
    public boolean shooterReady() {
        double target = shooter.getTargetRpm();
        return lastSpin && Math.abs(target - shooter.getCurrentRpm()) <= 0.05 * target;
    }

    public double spinVolts() {
        return spinVolts;
    }

    // ---------------- Mechanisms ----------------

    public boolean canFeed(Pose pose) {
        return goal.isRobotOnSelectedCellSide(pose.y());
    }

    public static boolean nearFlower(Pose p) {
        for (double[] z : FLOWER_ZONES) {
            if (p.x() >= z[0] && p.x() <= z[1] && p.y() >= z[2] && p.y() <= z[3]) return true;
        }
        return false;
    }

    public void setMechanisms(double intakePower, double transferPower, double gatePos, boolean rampUp) {
        if (intake != null) intake.setPower(intakePower);
        if (transfer != null) transfer.setPower(transferPower);
        if (gate != null) gate.setPosition(gatePos);
        if (ramp != null) ramp.setPosition(rampUp ? RAMP_UP : RAMP_DOWN);
    }

    /** Stops the flywheel and feed motors and closes the gate. The ramp stays put. */
    public void stop() {
        spinRequested = false;
        lastSpin = false;
        shooter.setSpinning(false).schedule();
        shooter.update();
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }

    // ---------------- Math ----------------

    private static double rpmAtVolts(double volts, double shotRpm, double shotVolts, double rpmPerVolt) {
        return shotRpm + rpmPerVolt * (volts - shotVolts);
    }

    // Quadratic through the three calibration shots, held at the end values outside that range
    private double fitByDistance(double d, double wall, double close, double closest) {
        d = Range.clip(d, Math.min(wallDist, closestDist), Math.max(wallDist, closestDist));
        return wall * (d - closeDist) * (d - closestDist) / ((wallDist - closeDist) * (wallDist - closestDist))
                + close * (d - wallDist) * (d - closestDist) / ((closeDist - wallDist) * (closeDist - closestDist))
                + closest * (d - wallDist) * (d - closeDist) / ((closestDist - wallDist) * (closestDist - closeDist));
    }
}
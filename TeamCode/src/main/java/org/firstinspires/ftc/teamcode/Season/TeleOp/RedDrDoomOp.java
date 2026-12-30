package org.firstinspires.ftc.teamcode.Season.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.Drivetrain;
import org.firstinspires.ftc.teamcode.Season.TeleOp.PoseStorage;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.firecontrol.NewShooterLeds;
import org.firstinspires.ftc.teamcode.firecontrol.VoltageCompensation;

@TeleOp(name = "RedDrDoomOp")
public class RedDrDoomOp extends LinearOpMode {
    private static final double TURRET_INIT_POS = 0.69;

    // Calibration shots: field position, RPM at REF_VOLTS, hood
    private static final double WALL_X = 58.0, WALL_Y = 8.0, WALL_SHOT_RPM = 3089, WALL_SHOT_HOOD = 0.137;
    private static final double CLOSE_X = 59.0, CLOSE_Y = 22, CLOSE_SHOT_RPM = 2912, CLOSE_SHOT_HOOD = 0.091;
    private static final double CLOSEST_X = 58.16, CLOSEST_Y = 29, CLOSEST_SHOT_RPM = 2947, CLOSEST_SHOT_HOOD = 0.045;

    private static final double KP = 0.00024;
    private static final double HOOD_MIN = 0.045, HOOD_MAX = 0.29;
    private static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.15;

    private static final Pose START_RED = new Pose(55.0, 8.0, Math.toRadians(90));
    private static final double HALF = 8.0, FIELD = 141.5; // HALF = robot center to bumper

    // Voltage compensation: one line per calibration shot
    private static final double REF_VOLTS = 12.9;
    private static final double WALL_RPM_PER_VOLT = -104.4, WALL_MIN_VOLTS = 12.57, WALL_MAX_VOLTS = 13.31;
    private static final double CLOSE_RPM_PER_VOLT = -226.6, CLOSE_MIN_VOLTS = 12.68, CLOSE_MAX_VOLTS = 13.28;
    private static final double CLOSEST_RPM_PER_VOLT = -547.6, CLOSEST_MIN_VOLTS = 12.83, CLOSEST_MAX_VOLTS = 13.04;

    private double wallDist, closeDist, closestDist;

    private static double rpmAtVolts(double volts, double shotRpm, double perVolt, double min, double max) {
        return shotRpm + perVolt * (Range.clip(volts, min, max) - REF_VOLTS);
    }

    // Quadratic through the three calibration shots, held at the end values outside that range
    private double fitByDistance(double d, double wall, double close, double closest) {
        d = Range.clip(d, Math.min(wallDist, closestDist), Math.max(wallDist, closestDist));
        return wall * (d - closeDist) * (d - closestDist) / ((wallDist - closeDist) * (wallDist - closestDist))
                + close * (d - wallDist) * (d - closestDist) / ((closeDist - wallDist) * (closeDist - closestDist))
                + closest * (d - wallDist) * (d - closeDist) / ((closestDist - wallDist) * (closestDist - closeDist));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        BioBuzzGoalSelector goal = new BioBuzzGoalSelector();
        goal.setAlliance("RED");
        follower.setPose(PoseStorage.pose != null ? PoseStorage.pose : START_RED);

        goal.update(WALL_Y);
        wallDist = Math.hypot(goal.x() - WALL_X, goal.y() - WALL_Y);
        closeDist = Math.hypot(goal.x() - CLOSE_X, goal.y() - CLOSE_Y);
        closestDist = Math.hypot(goal.x() - CLOSEST_X, goal.y() - CLOSEST_Y);

        Drivetrain drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);
        BioBuzzFlywheelShooter shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goal);
        NewShooterLeds leds = new NewShooterLeds();
        leds.init(hardwareMap, shooter);

        DcMotor intake = hardwareMap.tryGet(DcMotor.class, "intake");
        DcMotor transfer = hardwareMap.tryGet(DcMotor.class, "transfer");
        if (transfer != null) transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        Servo gate = hardwareMap.tryGet(Servo.class, "gate");
        Servo hood = hardwareMap.tryGet(Servo.class, "hood");

        BioBuzzTurret turret = new BioBuzzTurret();
        turret.init(hardwareMap, follower, goal);
        turret.setFireControl(null); // aim only: this OpMode controls the hood
        for (String name : new String[]{"turret", "turret1", "turretleft", "turretLeft",
                "turret2", "turretright", "turretRight"}) {
            Servo servo = hardwareMap.tryGet(Servo.class, name);
            if (servo != null) servo.setPosition(TURRET_INIT_POS);
        }

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        double spinVolts = battery.getVoltage();

        boolean feedPending = false, lastSpin = false, lastLT = false;
        double rpmTrim = 0;
        double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;
        ElapsedTime feedTimer = new ElapsedTime();

        // Read each hub's sensors in one bulk request per loop
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        // Last values written, so unchanged outputs aren't resent
        double lastIntake = 99, lastTransfer = 99, lastGate = 99, lastHood = 99;
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime telemetryTimer = new ElapsedTime();

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            Pose pose = follower.pose();

            // D-pad down = start position reset, D-pad right = nearest corner reset
            if (gamepad1.dpadDownWasPressed()) {
                follower.setPose(START_RED);
                pose = follower.pose();
            }
            if (gamepad1.dpadRightWasPressed()) {
                double x = pose.x() < FIELD / 2 ? HALF : FIELD - HALF;
                double y = pose.y() < FIELD / 2 ? HALF : FIELD - HALF;
                double h = Math.round(pose.heading() / (Math.PI / 2)) * (Math.PI / 2);
                follower.setPose(new Pose(x, y, h));
                pose = follower.pose();
            }

            goal.update(pose.y());
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
            turret.update();

            // Intake and gate
            // A/X/B are ignored while L2 is held, so they can't override the feed
            if (gamepad1.left_trigger <= 0.2) {
                if (gamepad1.a) { intakePower = 1; transferPower = 1; feedPending = false; }
                if (gamepad1.x) { intakePower = 0; transferPower = -1; }
                if (gamepad1.b) { intakePower = -1; transferPower = 1; }
            }
            if (gamepad1.rightBumperWasPressed()) {
                intakePower = 1;
                transferPower = -0.8;
                gatePos = GATE_CLOSED;
            }
            // L1: with both triggers held, only close the gate; alone, stop everything
            if (gamepad1.leftBumperWasPressed()) {
                gatePos = GATE_CLOSED;
                boolean bothTriggers = gamepad1.left_trigger > 0.2 && gamepad1.right_trigger > 0.2;
                if (!bothTriggers) {
                    intakePower = 0;
                    transferPower = 0;
                    feedPending = false;
                }
            }
            if (gamepad1.rightStickButtonWasPressed()) gatePos = GATE_OPEN;
            if (gamepad1.yWasPressed()) goal.toggleUpperCellUp();

            // RPM trim
            if (gamepad1.dpadUpWasPressed()) rpmTrim += 10;
            if (gamepad1.dpadLeftWasPressed()) rpmTrim -= 10;

            // Automatic RPM and hood. Battery is read once per spin-up.
            boolean spin = gamepad1.right_trigger > 0.2;
            if (spin && !lastSpin) spinVolts = battery.getVoltage();
            double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
            double targetRpm = fitByDistance(distance,
                    rpmAtVolts(spinVolts, WALL_SHOT_RPM, WALL_RPM_PER_VOLT, WALL_MIN_VOLTS, WALL_MAX_VOLTS),
                    rpmAtVolts(spinVolts, CLOSE_SHOT_RPM, CLOSE_RPM_PER_VOLT, CLOSE_MIN_VOLTS, CLOSE_MAX_VOLTS),
                    rpmAtVolts(spinVolts, CLOSEST_SHOT_RPM, CLOSEST_RPM_PER_VOLT, CLOSEST_MIN_VOLTS, CLOSEST_MAX_VOLTS));
            targetRpm = Range.clip(targetRpm + rpmTrim, 200, 6000);
            double hoodPos = Range.clip(
                    fitByDistance(distance, WALL_SHOT_HOOD, CLOSE_SHOT_HOOD, CLOSEST_SHOT_HOOD),
                    HOOD_MIN, HOOD_MAX);

            shooter.setKp(KP);
            shooter.setManualTargetRpm(targetRpm / VoltageCompensation.rpmScale(shooter.getVoltage()));
            if (spin != lastSpin) {
                shooter.setSpinning(spin).schedule();
                lastSpin = spin;
            }
            shooter.update();
            leds.update();

            // L2: open gate, wait 250 ms, feed. No side, turret or speed checks.
            boolean lt = gamepad1.left_trigger > 0.2;
            boolean feeding = intakePower == 1 && transferPower == -1;
            if (lt && !lastLT) { // fresh press
                gatePos = GATE_OPEN;
                if (!feeding && !feedPending) {
                    feedTimer.reset();
                    feedPending = true;
                }
            }
            lastLT = lt;
            if (feedPending && feedTimer.milliseconds() >= 250) {
                intakePower = 1;
                transferPower = -1;
                feedPending = false;
            }

            if (intake != null && intakePower != lastIntake) intake.setPower(lastIntake = intakePower);
            if (transfer != null && transferPower != lastTransfer) transfer.setPower(lastTransfer = transferPower);
            if (gate != null && gatePos != lastGate) gate.setPosition(lastGate = gatePos);
            if (hood != null && Math.abs(hoodPos - lastHood) > 0.002) hood.setPosition(lastHood = hoodPos);

            // Telemetry 4 times a second, not every loop
            if (telemetryTimer.milliseconds() >= 250) {
                telemetryTimer.reset();
                telemetry.addData("Loop", "%.1f ms", loopMs);
                telemetry.addData("RPM", "current %.0f | asked %.0f | shooter target %.0f",
                        shooter.getCurrentRpm(), targetRpm, shooter.getTargetRpm());
                telemetry.addData("Trim", "%+.0f RPM", rpmTrim);
                telemetry.addData("Spin-up voltage", "%.2f V", spinVolts);
                telemetry.addData("Distance", "%.1f in", distance);
                telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f",
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                telemetry.update();
            }
        }

        shooter.setSpinning(false).schedule();
        shooter.update();
        drivetrain.drive(0, 0, 0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }
}
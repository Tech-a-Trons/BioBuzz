package org.firstinspires.ftc.teamcode.Season.TeleOp.Comp2;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.Drivetrain;
import org.firstinspires.ftc.teamcode.Season.TeleOp.Comp1.PoseStorage;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.firecontrol.NewShooterLeds;
import org.firstinspires.ftc.teamcode.firecontrol.VoltageCompensation;

public abstract class BioBuzzTeleOpBase extends LinearOpMode {
    // Calibration shots (measured on the red side)
    private static final double WALL_X = 58.0, WALL_Y = 8.0, WALL_RPM = 3055, WALL_VOLTS = 13.31, WALL_HOOD = 0.137+-0.06+0.13, WALL_SLOPE = -104.4;
    private static final double CLOSE_X = 59.0, CLOSE_Y = 22, CLOSE_RPM = 3154, CLOSE_VOLTS = 12.36, CLOSE_HOOD = 0.091-0.06+0.09, CLOSE_SLOPE = -111.9;
    private static final double NEAR_X = 58.16, NEAR_Y = 29, NEAR_RPM = 3115, NEAR_VOLTS = 12.18, NEAR_HOOD = 0.035-0.06+0.09, NEAR_SLOPE = -261.2;

    private static final double KP = 0.00024;
    private static final double HOOD_MIN = 0.0, HOOD_MAX = 0.29;
    private static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.15;
    private static final double RAMP_DOWN = 0.05, RAMP_UP = 1.0;
    private static final double HALF = 8.0, FIELD = 141.5;

    // {minX, maxX, minY, maxY}
    private static final double[][] FLOWER_ZONES = {
            {0, 29, 34, 61},
            {34, 61, 112.5, 141.5},
            {112.5, 141.5, 80.5, 107.5},
            {80.5, 107.5, 0, 29}
    };

    private double wallDist, closeDist, nearDist;

    protected abstract String alliance();
    protected abstract Pose startPose();

    private static boolean nearFlower(Pose p) {
        for (double[] z : FLOWER_ZONES) {
            if (p.x() >= z[0] && p.x() <= z[1] && p.y() >= z[2] && p.y() <= z[3]) return true;
        }
        return false;
    }

    private double fit(double d, double wall, double close, double near) {
        d = Range.clip(d, Math.min(wallDist, nearDist), Math.max(wallDist, nearDist));
        return wall * (d - closeDist) * (d - nearDist) / ((wallDist - closeDist) * (wallDist - nearDist))
                + close * (d - wallDist) * (d - nearDist) / ((closeDist - wallDist) * (closeDist - nearDist))
                + near * (d - wallDist) * (d - closeDist) / ((nearDist - wallDist) * (nearDist - closeDist));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        // One bulk read per hub per loop
        LynxModule[] hubs = hardwareMap.getAll(LynxModule.class).toArray(new LynxModule[0]);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(PoseStorage.pose != null ? PoseStorage.pose : startPose());

        // Distances use the red goal, since the shots were measured on red
        BioBuzzGoalSelector goal = new BioBuzzGoalSelector();
        goal.setAlliance("RED");
        goal.update(WALL_Y);
        wallDist = Math.hypot(goal.x() - WALL_X, goal.y() - WALL_Y);
        closeDist = Math.hypot(goal.x() - CLOSE_X, goal.y() - CLOSE_Y);
        nearDist = Math.hypot(goal.x() - NEAR_X, goal.y() - NEAR_Y);
        goal.setAlliance(alliance());

        Drivetrain drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);
        BioBuzzFlywheelShooter shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goal);
        shooter.setKp(KP);
        NewShooterLeds leds = new NewShooterLeds();
        leds.init(hardwareMap, shooter);
        BioBuzzTurret turret = new BioBuzzTurret();
        turret.init(hardwareMap, follower, goal);
        turret.setFireControl(null);

        DcMotor intake = hardwareMap.tryGet(DcMotor.class, "intake");
        DcMotor transfer = hardwareMap.tryGet(DcMotor.class, "transfer");
        Servo ramp = hardwareMap.tryGet(Servo.class, "ramp");
        Servo gate = hardwareMap.tryGet(Servo.class, "gate");
        Servo hood = hardwareMap.tryGet(Servo.class, "hood");
        if (transfer != null) transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        double volts = battery.getVoltage();
        double scale = VoltageCompensation.rpmScale(volts);
        double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;
        boolean rampUp = false, feedPending = false, lastSpin = false, lastLT = false;
        ElapsedTime feedTimer = new ElapsedTime();

        // Last values sent, so hardware is only written on change
        double sentIntake = 2, sentTransfer = 2, sentGate = -1, sentHood = -1, sentRamp = -1;

        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            follower.update();
            Pose pose = follower.pose();

            if (gamepad1.dpadDownWasPressed()) {
                follower.setPose(startPose());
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

            if (gamepad1.a) { intakePower = 1; transferPower = 1; feedPending = false; }
            if (gamepad1.x) { intakePower = 0; transferPower = -1; }
            if (gamepad1.b) { intakePower = -1; transferPower = 1; }
            if (gamepad1.yWasPressed()) goal.toggleUpperCellUp();
            if (gamepad1.rightBumperWasPressed()) { intakePower = 1; transferPower = -0.8; gatePos = GATE_CLOSED; }

            // L3: ramp down
            if (gamepad1.leftStickButtonWasPressed()) rampUp = false;

            // L1: ramp up (not near a flower), close gate, and stop (unless both triggers are held)
            if (gamepad1.leftBumperWasPressed()) {
                if (!nearFlower(pose)) rampUp = true;
                gatePos = GATE_CLOSED;
                if (!(gamepad1.left_trigger > 0.2 && gamepad1.right_trigger > 0.2)) {
                    intakePower = 0;
                    transferPower = 0;
                    feedPending = false;
                }
            }
            if (gamepad1.rightStickButtonWasPressed()) gatePos = GATE_OPEN;

            boolean spin = gamepad1.right_trigger > 0.2;
            if (spin && !lastSpin) volts = battery.getVoltage();

            double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
            double rpm = Range.clip(fit(distance,
                    WALL_RPM + WALL_SLOPE * (volts - WALL_VOLTS),
                    CLOSE_RPM + CLOSE_SLOPE * (volts - CLOSE_VOLTS),
                    NEAR_RPM + NEAR_SLOPE * (volts - NEAR_VOLTS)), 200, 6000);
            double hoodPos = Range.clip(fit(distance, WALL_HOOD, CLOSE_HOOD, NEAR_HOOD), HOOD_MIN, HOOD_MAX);

            double command = rpm / scale;
            shooter.setManualTargetRpm(command);
            if (spin != lastSpin) {
                shooter.setSpinning(spin).schedule();
                lastSpin = spin;
            }
            shooter.update();
            double applied = shooter.getTargetRpm();
            if (spin && applied > 0) scale = Range.clip(applied / command, 0.8, 1.2);
            leds.update();

            boolean canFeed = goal.isRobotOnSelectedCellSide(pose.y());
            boolean lt = gamepad1.left_trigger > 0.2;
            if (lt && !lastLT && !feedPending && canFeed) {
                gatePos = GATE_OPEN;
                feedTimer.reset();
                feedPending = true;
            }
            lastLT = lt;
            if (feedPending && !canFeed) {
                feedPending = false;
                intakePower = 0;
                transferPower = 0;
                gatePos = GATE_CLOSED;
            }
            if (feedPending && feedTimer.milliseconds() >= 250) {
                intakePower = 1;
                transferPower = -1;
                feedPending = false;
            }

            double rampPos = rampUp ? RAMP_UP : RAMP_DOWN;
            if (intake != null && intakePower != sentIntake) intake.setPower(sentIntake = intakePower);
            if (transfer != null && transferPower != sentTransfer) transfer.setPower(sentTransfer = transferPower);
            if (gate != null && gatePos != sentGate) gate.setPosition(sentGate = gatePos);
            if (ramp != null && rampPos != sentRamp) ramp.setPosition(sentRamp = rampPos);
            if (hood != null && Math.abs(hoodPos - sentHood) > 0.001) hood.setPosition(sentHood = hoodPos);
        }

        shooter.setSpinning(false).schedule();
        shooter.update();
        drivetrain.drive(0, 0, 0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }
}
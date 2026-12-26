package org.firstinspires.ftc.teamcode.Season.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.Drivetrain;
import org.firstinspires.ftc.teamcode.Season.TeleOp.PoseStorage;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.firecontrol.NewShooterLeds;

@TeleOp(name = "RedDrDoomOp")
public class RedDrDoomOp extends LinearOpMode {
    private static final double TURRET_INIT_POS = 0.53;

    // Calibration shots: field position, RPM, hood
    private static final double WALL_X = 58.0, WALL_Y = 8.0, WALL_RPM = 700, WALL_HOOD = 0.157;
    private static final double MID_X = 59.0, MID_Y = 22.49, MID_RPM = 635, MID_HOOD = 0.11;
    private static final double NEAR_X = 58.16, NEAR_Y = 30.15, NEAR_RPM = 625, NEAR_HOOD = 0.09;

    private static final double KP = 0.000164;
    private static final double HOOD_MIN = 0.09, HOOD_MAX = 0.29;
    private static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.25;

    private static final Pose START_RED = new Pose(55.0, 8.0, Math.toRadians(90));
    private static final double HALF = 8.0, FIELD = 141.5; // HALF = robot center to bumper

    private double wallDist, midDist, nearDist;

    // Curve through the three shots, held at the end values outside that range
    private double fit(double d, double wall, double mid, double near) {
        d = Range.clip(d, Math.min(wallDist, nearDist), Math.max(wallDist, nearDist));
        return wall * (d - midDist) * (d - nearDist) / ((wallDist - midDist) * (wallDist - nearDist))
                + mid * (d - wallDist) * (d - nearDist) / ((midDist - wallDist) * (midDist - nearDist))
                + near * (d - wallDist) * (d - midDist) / ((nearDist - wallDist) * (nearDist - midDist));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        BioBuzzGoalSelector goal = new BioBuzzGoalSelector();
        goal.setAlliance("RED");
        follower.setPose(PoseStorage.pose != null ? PoseStorage.pose : START_RED);

        double cellY = BioBuzzGoalSelector.UPPER_CELL_Y_INCHES;
        double lowY = Math.min(cellY, FIELD - cellY);
        wallDist = Math.hypot(goal.x() - WALL_X, lowY - WALL_Y);
        midDist = Math.hypot(goal.x() - MID_X, lowY - MID_Y);
        nearDist = Math.hypot(goal.x() - NEAR_X, lowY - NEAR_Y);

        Drivetrain drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);
        BioBuzzFlywheelShooter shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goal);
        NewShooterLeds leds = new NewShooterLeds();
        leds.init(hardwareMap, shooter);

        DcMotor intake = hardwareMap.tryGet(DcMotor.class, "intake");
        DcMotor transfer = hardwareMap.tryGet(DcMotor.class, "transfer");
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

        boolean feedPending = false, lastSpin = false, lastLT = false;
        double rpmTrim = 0;
        double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;
        ElapsedTime feedTimer = new ElapsedTime();

        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            Pose pose = follower.pose();

            // D-pad down = absolute: reset to the starting position
            if (gamepad1.dpadDownWasPressed()) {
                follower.setPose(START_RED);
                pose = follower.pose();
            }
            // D-pad right = relative: seat in the nearest corner, then press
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
            if (gamepad1.a) { intakePower = 1; transferPower = 1; feedPending = false; }
            if (gamepad1.x) { intakePower = 0; transferPower = -1; }
            if (gamepad1.b) { intakePower = -1; transferPower = 1; }
            if (gamepad1.rightBumperWasPressed()) {
                intakePower = 1;
                transferPower = -0.8;
                gatePos = GATE_CLOSED;
            }
            if (gamepad1.leftBumperWasPressed()) {
                intakePower = 0;
                transferPower = 0;
                gatePos = GATE_CLOSED;
                feedPending = false;
            }
            if (gamepad1.rightStickButtonWasPressed()) gatePos = GATE_OPEN;

            // Automatic RPM and hood, with a small RPM trim
            if (gamepad1.dpadUpWasPressed()) rpmTrim += 25;
            if (gamepad1.dpadLeftWasPressed()) rpmTrim -= 25;
            double distance = Math.hypot(turret.getGoalX() - pose.x(), turret.getGoalY() - pose.y());
            double targetRpm = Range.clip(fit(distance, WALL_RPM, MID_RPM, NEAR_RPM) + rpmTrim, 200, 6000);
            double hoodPos = Range.clip(fit(distance, WALL_HOOD, MID_HOOD, NEAR_HOOD), HOOD_MIN, HOOD_MAX);

            shooter.setKp(KP);
            shooter.setManualTargetRpm(targetRpm);
            boolean spin = gamepad1.right_trigger > 0.2;
            if (spin != lastSpin) {
                shooter.setSpinning(spin).schedule();
                lastSpin = spin;
            }
            shooter.update();
            leds.update();

            // L2: open gate, wait 250 ms, then latch the feed
            boolean lt = gamepad1.left_trigger > 0.2;
            boolean canFeed = turret.isOnTarget();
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

            if (intake != null) intake.setPower(intakePower);
            if (transfer != null) transfer.setPower(transferPower);
            if (gate != null) gate.setPosition(gatePos);
            if (hood != null) hood.setPosition(hoodPos);

            telemetry.addData("RPM", "%.0f / %.0f (trim %+.0f)", shooter.getCurrentRpm(), targetRpm, rpmTrim);
            telemetry.addData("Distance", "%.1f in", distance);
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Aiming at", "x %.1f  y %.1f", turret.getGoalX(), turret.getGoalY());
            telemetry.addData("Feed", canFeed ? "ready" : "blocked: turret out of range");
            telemetry.addData("Battery", "%.2f V", shooter.getVoltage());
            telemetry.update();
        }

        shooter.setSpinning(false).schedule();
        shooter.update();
        drivetrain.drive(0, 0, 0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }
}
package org.firstinspires.ftc.teamcode.firecontrol.Teleops;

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

@TeleOp(name = "Simple Flywheel Tuner")
public class BioBuzzSimpleTuner extends LinearOpMode {
    private static final double TURRET_POS = 0.5;
    private static final double WALL_SHOT_RPM = 700; // straight shot, touching the field wall facing the goal
    // Second recorded shot: about one tile out from the wall spot (approx. x=59, y=24)
    private static final double CLOSE_SHOT_RPM = 635, CLOSE_SHOT_HOOD = 0.11;
    // Closest shot: x=58.16, y=30.15, heading 90
    private static final double CLOSEST_SHOT_RPM = 625, CLOSEST_SHOT_HOOD = 0.09;
    // Fit through y=8 (wall), y=22.49, y=30.15 at x about 58. Only valid on that line.
    private static double rpmForY(double y) {
        y = Range.clip(y, 8.0, 30.15);
        return 0.14358 * y * y - 8.8636 * y + 761.72;
    }
    private static double hoodForY(double y) {
        y = Range.clip(y, 8.0, 30.15);
        return 0.00002856 * y * y - 0.0041144 * y + 0.188088;
    }
    private static final double KP = 0.000144;
    private static final double HOOD_MIN = 0.09, HOOD_MAX = 0.29, HOOD_STEP = 0.01;

    private static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.25;
    private static final double HOOD_START = 0.157;

    private static final Pose START_RED = new Pose(55.0, 8.0, Math.toRadians(90));
    private static final Pose START_BLUE = new Pose(70.75, 8.6, Math.toRadians(270));
    private static final Pose FALLBACK_BLUE = new Pose(72.0, 72.0, Math.toRadians(-90));

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        BioBuzzGoalSelector goal = new BioBuzzGoalSelector();
        goal.setAlliance("RED");
        Pose fallback = goal.isRedAlliance() ? START_RED : FALLBACK_BLUE;
        follower.setPose(PoseStorage.pose != null ? PoseStorage.pose : fallback);

        Drivetrain drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);
        BioBuzzFlywheelShooter shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goal);

        DcMotor intake = hardwareMap.tryGet(DcMotor.class, "intake");
        DcMotor transfer = hardwareMap.tryGet(DcMotor.class, "transfer");
        Servo gate = hardwareMap.tryGet(Servo.class, "gate");
        Servo hood = hardwareMap.tryGet(Servo.class, "hood");
        Servo turret1 = findServo("turret", "turret1", "turretleft", "turretLeft");
        Servo turret2 = findServo("turret2", "turretright", "turretRight");

        boolean tuning = true;
        boolean feedPending = false, holdFeed = false, lastSpin = false;
        double targetRpm = WALL_SHOT_RPM;
        double hoodPos = HOOD_START;
        double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;
        ElapsedTime feedTimer = new ElapsedTime();

        // Copies of the gamepad, used to detect new presses
        boolean lastToggle = false, lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastRB = false, lastLB = false, lastY = false, lastBack = false, lastR3 = false;
        boolean lastLT = false, lastA = false, lastB = false, lastX = false;

        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            Pose pose = follower.pose();
            goal.update(pose.y());
            drivetrain.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

            boolean toggle = gamepad1.touchpad || (gamepad1.start && !gamepad1.a && !gamepad1.b);
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            boolean y = gamepad1.y, back = gamepad1.back, r3 = gamepad1.right_stick_button;
            boolean lt = gamepad1.left_trigger > 0.2;

            if (toggle && !lastToggle) {
                tuning = !tuning;
                feedPending = false;
                holdFeed = false;
                intakePower = 0;
                transferPower = 0;
                gatePos = GATE_CLOSED;
            }

            // Both modes: D-pad = RPM
            if (up && !lastUp) targetRpm += 25;
            if (down && !lastDown) targetRpm -= 25;
            if (right && !lastRight) targetRpm += 5;
            if (left && !lastLeft) targetRpm -= 5;

            if (tuning) {
                // A = wall shot preset, B = closer shot preset
                if (gamepad1.a && !lastA) { targetRpm = WALL_SHOT_RPM; hoodPos = HOOD_START; }
                if (gamepad1.b && !lastB) { targetRpm = CLOSE_SHOT_RPM; hoodPos = CLOSE_SHOT_HOOD; }
                if (gamepad1.x && !lastX) { targetRpm = CLOSEST_SHOT_RPM; hoodPos = CLOSEST_SHOT_HOOD; }
                // Y = RPM and hood from the equations
                if (y && !lastY) { targetRpm = rpmForY(pose.y()); hoodPos = hoodForY(pose.y()); }
                // Bumpers = hood (lower value = steeper)
                if (rb && !lastRB) hoodPos = Math.max(HOOD_MIN, hoodPos - HOOD_STEP);
                if (lb && !lastLB) hoodPos = Math.min(HOOD_MAX, hoodPos + HOOD_STEP);
            } else {
                if (gamepad1.a) { intakePower = 1; transferPower = 1; feedPending = false; }
                if (gamepad1.x) { intakePower = 0; transferPower = -1; }
                if (gamepad1.b) { intakePower = -1; transferPower = 1; }
                if (y && !lastY) goal.toggleUpperCellUp();
                if (rb && !lastRB) { intakePower = 1; transferPower = -0.8; gatePos = GATE_CLOSED; }
                if (lb && !lastLB) {
                    intakePower = 0;
                    transferPower = 0;
                    gatePos = GATE_CLOSED;
                    feedPending = false;
                }
                if (r3 && !lastR3) gatePos = GATE_OPEN;
                if (back && !lastBack) {
                    follower.setPose(goal.isRedAlliance() ? START_RED : START_BLUE);
                }
            }

            // Flywheel
            shooter.setKp(KP);
            boolean spin = gamepad1.right_trigger > 0.2;
            targetRpm = Range.clip(targetRpm, 200, 6000);
            // Battery offset, only while shooting. targetRpm itself stays unchanged.
            double offset = 0;
            if (spin) {
                double volts = shooter.getVoltage();
                if (volts <= 12.3) offset = 20;
                else if (volts >= 13.0) offset = -10;
            }
            shooter.setManualTargetRpm(targetRpm + offset);
            if (spin != lastSpin) {
                shooter.setSpinning(spin).schedule();
                lastSpin = spin;
            }
            shooter.update();

            // L2: open gate, wait 250 ms, feed. Hold in tuner, latched in teleop.
            boolean canFeed = goal.isRobotOnSelectedCellSide(pose.y());
            if (lt && !lastLT && !feedPending && canFeed) {
                gatePos = GATE_OPEN;
                feedTimer.reset();
                feedPending = true;
                holdFeed = tuning;
            }
            if ((holdFeed && !lt) || ((holdFeed || feedPending) && !canFeed)) {
                feedPending = false;
                holdFeed = false;
                intakePower = 0;
                transferPower = 0;
                gatePos = GATE_CLOSED;
            }
            if (feedPending && feedTimer.milliseconds() >= 250) {
                intakePower = 1;
                transferPower = -1;
                feedPending = false;
            }

            lastToggle = toggle;
            lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
            lastRB = rb; lastLB = lb; lastY = y; lastBack = back; lastR3 = r3; lastLT = lt; lastA = gamepad1.a; lastB = gamepad1.b; lastX = gamepad1.x;

            if (intake != null) intake.setPower(intakePower);
            if (transfer != null) transfer.setPower(transferPower);
            if (gate != null) gate.setPosition(gatePos);
            if (hood != null) hood.setPosition(hoodPos);
            if (turret1 != null) turret1.setPosition(TURRET_POS);
            if (turret2 != null) turret2.setPosition(TURRET_POS);

            double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
            telemetry.addData("Mode", tuning ? "TUNER" : "TELEOP");
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Battery", "%.2f V (offset %+.0f RPM)", shooter.getVoltage(), offset);
            telemetry.addData("Current RPM", "%.0f", shooter.getCurrentRpm());
            telemetry.addData("kP (fixed)", "%.6f", KP);
            telemetry.addData("Hood", "%.3f", hoodPos);
            telemetry.addData("Distance to goal", "%.1f in", distance);
            telemetry.addData("Feed", canFeed ? "ready" : "blocked: wrong field side");
            telemetry.addLine("D-pad: RPM | R2: spin | L2: feed");
            telemetry.addLine(tuning ? "R1/L1: hood | A: wall shot | B: closer shot | X: closest | Y: equation" : "A/X/B/Y/R1/L1 as before | R3: gate | Back: reset pose");
            telemetry.update();
        }

        shooter.setSpinning(false).schedule();
        shooter.update();
        drivetrain.drive(0, 0, 0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }

    private Servo findServo(String... names) {
        for (String name : names) {
            Servo servo = hardwareMap.tryGet(Servo.class, name);
            if (servo != null) return servo;
        }
        return null;
    }
}
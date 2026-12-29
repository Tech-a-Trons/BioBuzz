package org.firstinspires.ftc.teamcode.Season.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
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

@TeleOp(name = "tuningkp")
public class tuningkp extends LinearOpMode {
    private static final double TURRET_INIT_POS = 0.53;

    // Calibration shots: field position, RPM, hood
    // RPMs are placeholders in real motor RPM: replace with the measured value at each spot
    private static final double WALL_X = 58.0, WALL_Y = 8.0, WALL_SHOT_RPM = 3400, WALL_SHOT_HOOD = 0.157;
    private static final double CLOSE_X = 59.0, CLOSE_Y = 22.49, CLOSE_SHOT_RPM = 3400, CLOSE_SHOT_HOOD = 0.11;
    private static final double CLOSEST_X = 58.16, CLOSEST_Y = 29, CLOSEST_SHOT_RPM = 3400, CLOSEST_SHOT_HOOD = 0.085;

    private static final double KP = 0.00024;
    private static final double KP_STEP = 0.00001;
    private static final double HOOD_MIN = 0.085, HOOD_MAX = 0.29, HOOD_STEP = 0.01;

    // Feed only when the flywheel is within this fraction of target
    private static final double SPEED_TOLERANCE = 0.05;

    // Hood assist: moves the hood while the flywheel is off its target speed
    private static final double HOOD_PER_RPM = 0;             // off until the encoder reads; then try 0.0004
    private static final double ASSIST_DEADBAND_RPM = 20;
    private static final double MAX_HOOD_ASSIST = 0.03;
    private static final double SETTLED_ERROR_RPM = 0;

    private static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.15;

    private static final Pose START_RED = new Pose(55.0, 8.0, Math.toRadians(90));
    private static final double HALF = 8.0, FIELD = 141.5; // HALF = robot center to bumper

    private double wallDist, closeDist, closestDist;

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

        boolean tuning = true;
        boolean feedPending = false, holdFeed = false, lastSpin = false;
        double rpmTrim = 0, hoodTrim = 0;
        double kp = KP;
        double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;
        ElapsedTime feedTimer = new ElapsedTime();

        boolean lastToggle = false;
        boolean lastRB = false, lastLB = false, lastY = false, lastR3 = false;
        boolean lastLT = false, lastA = false;

        waitForStart();

        while (opModeIsActive()) {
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

            boolean toggle = gamepad1.touchpad || (gamepad1.start && !gamepad1.a && !gamepad1.b);
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            boolean y = gamepad1.y, r3 = gamepad1.right_stick_button;
            boolean lt = gamepad1.left_trigger > 0.2;

            if (toggle && !lastToggle) {
                tuning = !tuning;
                feedPending = false;
                holdFeed = false;
                intakePower = 0;
                transferPower = 0;
                gatePos = GATE_CLOSED;
            }

            if (gamepad1.dpadUpWasPressed()) rpmTrim += 50;
            if (gamepad1.dpadLeftWasPressed()) rpmTrim -= 50;

            boolean fineUp = gamepad1.bWasPressed(), fineDown = gamepad1.xWasPressed();
            if (tuning && fineUp && !gamepad1.start) rpmTrim += 5;
            if (tuning && fineDown) rpmTrim -= 5;

            if (tuning) {
                if (rb && !lastRB) hoodTrim -= HOOD_STEP;
                if (lb && !lastLB) hoodTrim += HOOD_STEP;
                if (y && !lastY) kp += KP_STEP;
                if (gamepad1.a && !lastA && !gamepad1.start) kp = Math.max(0, kp - KP_STEP);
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
            }

            // Automatic RPM and hood from the distance to the goal
            double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
            double targetRpm = Range.clip(
                    fitByDistance(distance, WALL_SHOT_RPM, CLOSE_SHOT_RPM, CLOSEST_SHOT_RPM) + rpmTrim,
                    200, 6000);
            double hoodPos = Range.clip(
                    fitByDistance(distance, WALL_SHOT_HOOD, CLOSE_SHOT_HOOD, CLOSEST_SHOT_HOOD) + hoodTrim,
                    HOOD_MIN, HOOD_MAX);

            // Flywheel
            shooter.setKp(kp);
            boolean spin = gamepad1.right_trigger > 0.2;
            shooter.setManualTargetRpm(targetRpm);
            if (spin != lastSpin) {
                shooter.setSpinning(spin).schedule();
                lastSpin = spin;
            }
            shooter.update();
            leds.update();

            double rpmError = shooter.getTargetRpm() - shooter.getCurrentRpm();
            boolean upToSpeed = spin && shooter.isSpinning()
                    && Math.abs(rpmError) <= SPEED_TOLERANCE * shooter.getTargetRpm();

            double hoodAssist = 0;
            if (spin) {
                double shortfall = rpmError - SETTLED_ERROR_RPM;
                double excess = Math.max(0, Math.abs(shortfall) - ASSIST_DEADBAND_RPM);
                hoodAssist = Range.clip(Math.signum(shortfall) * excess * HOOD_PER_RPM,
                        -MAX_HOOD_ASSIST, MAX_HOOD_ASSIST);
                hoodPos = Range.clip(hoodPos + hoodAssist, HOOD_MIN, HOOD_MAX);
            }

            // L2: open gate, wait 250 ms, feed. Hold in tuner, latched in teleop.
            boolean canFeed = goal.isRobotOnSelectedCellSide(pose.y()) && turret.isOnTarget();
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
            lastRB = rb; lastLB = lb; lastY = y; lastR3 = r3; lastLT = lt;
            lastA = gamepad1.a;

            // L2 feed (intake 1, transfer -1) pauses until the flywheel is up to speed
            boolean hold = intakePower == 1 && transferPower == -1 && !upToSpeed;
            if (intake != null) intake.setPower(hold ? 0 : intakePower);
            if (transfer != null) transfer.setPower(hold ? 0 : transferPower);
            if (gate != null) gate.setPosition(gatePos);
            if (hood != null) hood.setPosition(hoodPos);

            telemetry.addData("Mode", tuning ? "TUNER" : "TELEOP");
            telemetry.addData("kP", "%.6f", kp);
            telemetry.addData("RPM", "current %.0f | target %.0f",
                    shooter.getCurrentRpm(), shooter.getTargetRpm());
            telemetry.addData("RPM error", "%.0f", rpmError);
            telemetry.addData("Feed", !canFeed ? "blocked: side or turret" : hold ? "waiting for speed"
                    : upToSpeed ? "ready" : "flywheel not at speed");
            telemetry.addData("Power", "%.3f", shooter.getPower());
            telemetry.addData("Battery", "%.2f V", shooter.getVoltage());
            telemetry.addData("Trim", "%+.0f RPM, %+.3f hood", rpmTrim, hoodTrim);
            telemetry.addData("Hood", "%.3f", hoodPos);
            telemetry.addData("Distance to goal", "%.1f in", distance);
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Turret", "%.1f deg", turret.getTargetDeg());
            telemetry.addLine(tuning ? "R1/L1: hood | Y/A: kP | B/X: RPM +/-5 | D-pad up/left: +/-50" : "A/X/B/Y/R1/L1 as before | R3: gate");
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
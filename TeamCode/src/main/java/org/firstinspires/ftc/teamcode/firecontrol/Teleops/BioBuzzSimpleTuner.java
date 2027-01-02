package org.firstinspires.ftc.teamcode.firecontrol.Teleops;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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

@TeleOp(name = "Simple Flywheel Tuner")
public class BioBuzzSimpleTuner extends LinearOpMode {
    private static final double TURRET_INIT_POS = 0;

    // Calibration shots: field position, RPM at REF_VOLTS, hood
    // Calibration shots: field position, RPM and battery volts from one sheet reading, hood
    private static final double WALL_X = 58.0, WALL_Y = 8.0, WALL_SHOT_RPM = 3055, WALL_SHOT_VOLTS = 13.31, WALL_SHOT_HOOD = 0.137-0.06;
    private static final double CLOSE_X = 59.0, CLOSE_Y = 22, CLOSE_SHOT_RPM = 3154, CLOSE_SHOT_VOLTS = 12.36, CLOSE_SHOT_HOOD = 0.091-0.06;
    private static final double CLOSEST_X = 58.16, CLOSEST_Y = 29, CLOSEST_SHOT_RPM = 3115, CLOSEST_SHOT_VOLTS = 12.18, CLOSEST_SHOT_HOOD = 0.035-0.06;
    private static final double KP = 0.00024;
    private static final double RPM_GAIN = 0; //320
    private static final double KP_STEP = 0.00001;
    private static final double HOOD_MIN = 0.0, HOOD_MAX = 0.29, HOOD_STEP = 0.01;

    // Hood assist: moves the hood while the flywheel is off its target speed
    private static final double HOOD_PER_RPM = 0;             // off until the encoder reads; then try 0.0004
    private static final double ASSIST_DEADBAND_RPM = 20;     // ignore small speed noise
    private static final double MAX_HOOD_ASSIST = 0.03;
    private static final double SETTLED_ERROR_RPM = 0;        // target minus current on a good, settled shot

    private static final double GATE_OPEN = 0.0, GATE_CLOSED = 0.15;
    private static final double RAMP_DOWN = 0.05, RAMP_UP = 1.0;

    // The ramp cannot be raised inside these: {minX, maxX, minY, maxY}
    private static final double[][] FLOWER_ZONES = {
            {0, 29, 34, 61},             // left
            {34, 61, 112.5, 141.5},      // top
            {112.5, 141.5, 80.5, 107.5}, // right
            {80.5, 107.5, 0, 29}         // bottom
    };

    private static final Pose START_RED = new Pose(55.0, 8.0, Math.toRadians(90));
    private static final double HALF = 8.0, FIELD = 141.5; // HALF = robot center to bumper

    // Voltage compensation: one straight line per calibration shot, through that shot's
    // sheet reading, with the slope fitted to all of its readings. No voltage limits.
    //   RPM = SHOT_RPM + RPM_PER_VOLT * (volts - SHOT_VOLTS)
    private static final double WALL_RPM_PER_VOLT = -104.4;    // 3 shots
    private static final double CLOSE_RPM_PER_VOLT = -111.9;   // 9 shots
    private static final double CLOSEST_RPM_PER_VOLT = -261.2; // 8 shots
    private static final boolean VOLTAGE_COMP = true; // set true to restore

    private static boolean nearFlower(Pose p) {
        for (double[] z : FLOWER_ZONES) {
            if (p.x() >= z[0] && p.x() <= z[1] && p.y() >= z[2] && p.y() <= z[3]) return true;
        }
        return false;
    }

    private static double rpmAtVolts(double volts, double shotRpm, double shotVolts, double rpmPerVolt) {
        if (!VOLTAGE_COMP) return shotRpm + RPM_GAIN;
        return shotRpm + RPM_GAIN + rpmPerVolt * (volts - shotVolts);
    }

    private static double wallRpm(double volts) {
        return rpmAtVolts(volts, WALL_SHOT_RPM, WALL_SHOT_VOLTS, WALL_RPM_PER_VOLT);
    }

    private static double closeRpm(double volts) {
        return rpmAtVolts(volts, CLOSE_SHOT_RPM, CLOSE_SHOT_VOLTS, CLOSE_RPM_PER_VOLT);
    }

    private static double closestRpm(double volts) {
        return rpmAtVolts(volts, CLOSEST_SHOT_RPM, CLOSEST_SHOT_VOLTS, CLOSEST_RPM_PER_VOLT);
    }

    // Distance from each calibration spot to the goal, filled in at init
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

        // Measure the calibration distances against the goal used from that side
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
        Servo ramp = hardwareMap.tryGet(Servo.class, "ramp");
        Servo gate = hardwareMap.tryGet(Servo.class, "gate");
        Servo hood = hardwareMap.tryGet(Servo.class, "hood");
        BioBuzzTurret turret = new BioBuzzTurret();
        turret.init(hardwareMap, follower, goal);
        turret.setFireControl(null); // aim only: this OpMode controls the hood
        // Hold the old position (0.53) during Init; aiming takes over after Play
//        for (String name : new String[]{"turret", "turret1", "turretleft", "turretLeft",
//                "turret2", "turretright", "turretRight"}) {
//            Servo servo = hardwareMap.tryGet(Servo.class, name);
//            if (servo != null) servo.setPosition(TURRET_INIT_POS);
//        }

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        double spinVolts = battery.getVoltage(); // updated each time the flywheel starts

        boolean tuning = true;
        boolean feedPending = false, holdFeed = false, lastSpin = false;
        boolean rampUp = false;
        double rpmTrim = 0, hoodTrim = 0;
        double kp = KP;
        double targetRpm = wallRpm(spinVolts);
        double hoodPos = WALL_SHOT_HOOD;
        double intakePower = 0, transferPower = 0, gatePos = GATE_CLOSED;
        ElapsedTime feedTimer = new ElapsedTime();

        // Copies of the gamepad, used to detect new presses
        boolean lastToggle = false;
        boolean lastRB = false, lastLB = false, lastY = false, lastR3 = false;
        boolean lastLT = false;
        boolean lastA = false;

        double shooterScale = VoltageCompensation.rpmScale(battery.getVoltage());

        waitForStart();

        while (opModeIsActive()) {
            if (transfer != null) transfer.setDirection(DcMotorSimple.Direction.REVERSE);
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
            turret.update(); // always aiming at the goal, in both modes

            boolean toggle = gamepad1.touchpad || (gamepad1.start && !gamepad1.a && !gamepad1.b);
            boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;
            boolean y = gamepad1.y, r3 = gamepad1.right_stick_button;
            boolean lt = gamepad1.left_trigger > 0.2;

            // L1: ramp up (blocked near any flower). L3: ramp down (always allowed).
            boolean inFlowerZone = nearFlower(pose);
            if (lb && !lastLB && !inFlowerZone) rampUp = true;
            if (gamepad1.leftStickButtonWasPressed()) rampUp = false;
            if (ramp != null) ramp.setPosition(rampUp ? RAMP_UP : RAMP_DOWN);

            if (toggle && !lastToggle) {
                tuning = !tuning;
                feedPending = false;
                holdFeed = false;
                intakePower = 0;
                transferPower = 0;
                gatePos = GATE_CLOSED;
            }

            // Both modes: D-pad up/left = RPM +/-10
            if (gamepad1.dpadUpWasPressed()) rpmTrim += 10;
            if (gamepad1.dpadLeftWasPressed()) rpmTrim -= 10;

            // TUNER only: B/X = RPM +/-5
            boolean fineUp = gamepad1.bWasPressed(), fineDown = gamepad1.xWasPressed();
            if (tuning && fineUp && !gamepad1.start) rpmTrim += 5;
            if (tuning && fineDown) rpmTrim -= 5;

            if (tuning) {
                // Bumpers = hood (lower value = steeper)
                if (rb && !lastRB) hoodTrim -= HOOD_STEP;
                if (lb && !lastLB) hoodTrim += HOOD_STEP;

                // Y = raise kP, A = lower kP (not while Start is held)
                if (y && !lastY) kp += KP_STEP;
                if (gamepad1.a && !lastA && !gamepad1.start) kp = Math.max(0, kp - KP_STEP);
            } else {
                if (gamepad1.a) { intakePower = 1; transferPower = 1; feedPending = false; }
                if (gamepad1.x) { intakePower = 0; transferPower = -1; }
                if (gamepad1.b) { intakePower = -1; transferPower = 1; }
                if (y && !lastY) goal.toggleUpperCellUp();
                if (rb && !lastRB) { intakePower = 1; transferPower = -0.8; gatePos = GATE_CLOSED; }
                // L1: with both triggers held, only close the gate; alone, stop everything
                if (lb && !lastLB) {
                    gatePos = GATE_CLOSED;
                    boolean bothTriggers = gamepad1.left_trigger > 0.2 && gamepad1.right_trigger > 0.2;
                    if (!bothTriggers) {
                        intakePower = 0;
                        transferPower = 0;
                        feedPending = false;
                    }
                }
                if (r3 && !lastR3) gatePos = GATE_OPEN;
            }

            // Battery voltage is read once per spin-up, before the motors load it
            boolean spin = gamepad1.right_trigger > 0.2;
            if (spin && !lastSpin) spinVolts = battery.getVoltage();

            // Each calibration shot's RPM at that voltage
            double wallRpm = wallRpm(spinVolts);
            double closeRpm = closeRpm(spinVolts);
            double closestRpm = closestRpm(spinVolts);
            // Automatic RPM and hood from the distance to the goal
            double distance = Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
            targetRpm = fitByDistance(distance, wallRpm, closeRpm, closestRpm) + rpmTrim;
            hoodPos = Range.clip(
                    fitByDistance(distance, WALL_SHOT_HOOD, CLOSE_SHOT_HOOD, CLOSEST_SHOT_HOOD) + hoodTrim,
                    HOOD_MIN, HOOD_MAX);

            // Flywheel
            shooter.setKp(kp);
            targetRpm = Range.clip(targetRpm, 200, 6000);
            // Undo the scale the shooter applied last loop, so its final target equals targetRpm
            double command = targetRpm / shooterScale;
            shooter.setManualTargetRpm(command);
            if (spin != lastSpin) {
                shooter.setSpinning(spin).schedule();
                lastSpin = spin;
            }
            shooter.update();

            // Measure what the shooter actually did to the command
            double applied = shooter.getTargetRpm();
            if (spin && applied > 0) shooterScale = Range.clip(applied / command, 0.8, 1.2);
            leds.update();

            // Too slow: flatten the hood (higher value). Too fast: steepen it.
            // hoodPos is recalculated every loop, so this never accumulates.
            double hoodAssist = 0;
            if (spin) {
                double shortfall = shooter.getTargetRpm() - shooter.getCurrentRpm() - SETTLED_ERROR_RPM;
                double excess = Math.max(0, Math.abs(shortfall) - ASSIST_DEADBAND_RPM);
                hoodAssist = Range.clip(Math.signum(shortfall) * excess * HOOD_PER_RPM,
                        -MAX_HOOD_ASSIST, MAX_HOOD_ASSIST);
                hoodPos = Range.clip(hoodPos + hoodAssist, HOOD_MIN, HOOD_MAX);
            }

            // L2: open gate, wait 250 ms, feed. Hold in tuner, latched in teleop.
            boolean canFeed = goal.isRobotOnSelectedCellSide(pose.y()); //&& turret.isOnTarget();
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

            if (intake != null) intake.setPower(intakePower);
            if (transfer != null) transfer.setPower(transferPower);
            if (gate != null) gate.setPosition(gatePos);
            if (hood != null) hood.setPosition(hoodPos);

            telemetry.addData("Mode", tuning ? "TUNER" : "TELEOP");
            telemetry.addData("Ramp", "%s%s", rampUp ? "UP" : "DOWN", inFlowerZone ? " (flower zone)" : "");
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            for (String name : new String[]{"outtakeleft", "outtakeright"}) {
                DcMotor m = hardwareMap.tryGet(DcMotor.class, name);
                telemetry.addData(name + " ticks", m == null ? "not found" : String.valueOf(m.getCurrentPosition()));
            }
            Pose now = follower.pose();
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f",
                    now.x(), now.y(), Math.toDegrees(now.heading()));
            telemetry.addData("Turret", "%.1f deg, servo %.3f", turret.getTargetDeg(), turret.getServoPosition());
            telemetry.addData("Trim", "%+.0f RPM, %+.3f hood", rpmTrim, hoodTrim);
            telemetry.addData("Spin-up voltage", "%.2f V", spinVolts);
            telemetry.addData("RPM at this voltage", "wall %.0f / close %.0f / closest %.0f",
                    wallRpm, closeRpm, closestRpm);
            telemetry.addData("RPM error", "%.0f", shooter.getTargetRpm() - shooter.getCurrentRpm());
            telemetry.addData("Hood assist", "%+.3f", hoodAssist);
            telemetry.addData("Current RPM", "%.0f", shooter.getCurrentRpm());
            telemetry.addData("Power", "%.3f", shooter.getPower());
            telemetry.addData("kP", "%.6f", kp);
            telemetry.addData("Hood", "%.3f", hoodPos);
            telemetry.addData("Distance to goal", "%.1f in", distance);
            telemetry.addData("Calibrated at", "%.1f / %.1f / %.1f in", wallDist, closeDist, closestDist);
            telemetry.addData("Feed", canFeed ? "ready" : "blocked: wrong side or turret off target");
            telemetry.addData("Heading", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Wrap", "side %d, offset %.1f",
                    turret.getWrapSide(), BioBuzzTurret.WRAP_OFFSET_DEG);
            telemetry.addData("Blinkin", hardwareMap.tryGet(
                    com.qualcomm.hardware.rev.RevBlinkinLedDriver.class, "blinkin") == null ? "NOT FOUND" : "found");
            telemetry.addData("LED check", "spinning %b | error %.0f | allowed %.0f",
                    shooter.isSpinning(),
                    shooter.getTargetRpm() - shooter.getCurrentRpm(),
                    0.05 * shooter.getTargetRpm());
            telemetry.addData("Asked vs final", "%.0f / %.0f", targetRpm, shooter.getTargetRpm());
            telemetry.addLine("D-pad up/left: RPM | down: start reset | right: corner reset | R2: spin | L2: feed | L1: ramp up | L3: ramp down");
            telemetry.addLine(tuning ? "R1/L1: hood | Y/A: kP | B/X: RPM +/-5" : "A/X/B/Y/R1/L1 as before | R3: gate");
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
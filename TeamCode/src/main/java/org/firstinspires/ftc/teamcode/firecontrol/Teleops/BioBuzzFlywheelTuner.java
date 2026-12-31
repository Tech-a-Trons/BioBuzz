/*
 * BioBuzzFlywheelTuner.java - Field Driving, Pedro Pathing Coordinate & Flywheel RPM Tuner
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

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
import org.firstinspires.ftc.teamcode.Season.TeleOp.Comp1.PoseStorage;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.firecontrol.ShotLUT;
import org.firstinspires.ftc.teamcode.firecontrol.ShotParameters;

/**
 * Diagnostic & Calibration OpMode with live Pedro Pathing driving, full TeleOp controls,
 * and flywheel RPM/kP tuning on a single controller (Gamepad 1) using a mode toggle.
 *
 * Always Active (both modes):
 * - Left Stick: Drive robot (Translate Forward/Backward & Strafe Left/Right)
 * - Right Stick X: Turn robot (Rotate Left/Right)
 * - Right Trigger (R2, hold): Spin flywheel at target RPM
 * - Left Trigger (L2): Open gate, wait 250 ms, then feed (blocked on opposite CELL side)
 * - R3 / L3 (Right/Left Stick Click): Adjust target RPM (±25 RPM)
 * - Right Stick Y: Move hood manually (switches hood to MANUAL; up = steeper, down = flatter)
 * - Start (Options) / Touchpad: Toggle between TUNER mode and TELEOP mode
 *
 * TUNER Mode (default):
 * - D-Pad Up / Down: Adjust target RPM (±25 RPM coarse)
 * - D-Pad Right / Left: Adjust target RPM (±5 RPM fine)
 * - R1 / L1 Bumpers: Adjust kP feedback gain (±0.000005)
 * - Button A: Save Calibration Point 1 (Current X, Y, Heading, Distance, RPM, Hood)
 * - Button B: Save Calibration Point 2 (Current X, Y, Heading, Distance, RPM, Hood)
 * - Button X: Clear saved calibration points
 * - Button Y: Reset RPM to LUT RPM at current distance (or 850 if outside 20-110 in)
 * - Back: Toggle hood between AUTO (LUT) and MANUAL
 * - L2 (hold): Feed test sample after 250 ms gate delay; stops & closes gate on release
 *
 * TELEOP Mode (matches BioBuzzAllianceFireControlTeleOp):
 * - Button A (Cross): Collect (intake=1, transfer=1) & cancel pending feed
 * - Button X (Square): Transfer (intake=0, transfer=-1)
 * - Button B (Circle): Repel (intake=-1, transfer=1)
 * - Button Y (Triangle): Toggle/Confirm upward CELL selection
 * - R1 Bumper: Feed slow (intake=1, transfer=-0.8) & close gate
 * - L1 Bumper: Stop intake/transfer, close gate & cancel pending feed
 * - D-Pad Left: Open hood gate
 * - D-Pad Right / Back: Reset alliance starting pose
 * - L2 (press): Open gate, wait 250 ms, then latch feed (stop with L1, R1, or A)
 */
@TeleOp(name = "Fire Control Flywheel Distance Tuner")
public class BioBuzzFlywheelTuner extends LinearOpMode {
    private static final double LAUNCHER_FORWARD_OFFSET_INCHES = -1.43995; // -36.574625 mm
    private static final double LAUNCHER_LEFT_OFFSET_INCHES = 0.0;

    private static final Pose FALLBACK_BLUE = new Pose(72.0, 72.0, Math.toRadians(-90)); // Matches BioBuzzAllianceTurretTeleOp
    private static final Pose START_BLUE = new Pose(70.75, 8.6, Math.toRadians(270));
    private static final Pose START_RED  = new Pose(55.0, 8.0, Math.toRadians(90));

    private static final double GATE_OPEN = 0.0;
    private static final double GATE_CLOSED = 0.25;
    private static final double HOOD_UP = 0.15;
    private static final double HOOD_MIN_POS = 0.29;
    private static final double HOOD_MAX_POS = 0.15;
    private static final double HOOD_STEP = 0.01;
    private static final double HOOD_STICK_SPEED = 0.25; // servo units per second at full stick
    private static final double HOOD_STICK_DEADZONE = 0.15;
    private static final double TURRET_FIXED_POS = BioBuzzTurret.SERVO_CENTER_POS; // 0.53
    private static final long GATE_OPEN_DELAY_MS = 250;

    private enum ControlMode {
        TUNER,
        TELEOP
    }

    private BioBuzzFlywheelShooter shooter;
    private Drivetrain drivetrain;
    private BioBuzzGoalSelector goalSelector;

    private DcMotor intake;
    private DcMotor transfer;
    private Servo gate;
    private Servo hood;
    private Servo turretServo1;
    private Servo turretServo2;

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        goalSelector = new BioBuzzGoalSelector();
        goalSelector.setAlliance("RED");
        Pose fallback = goalSelector.isRedAlliance() ? START_RED : FALLBACK_BLUE;
        follower.setPose(PoseStorage.pose != null ? PoseStorage.pose : fallback);
        ShotLUT simulationLut = ShotLUT.createBioBuzzDefaultTable();

        drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);

        shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goalSelector);

        try { intake = hardwareMap.dcMotor.get("intake"); } catch (Exception ignored) {}
        try { transfer = hardwareMap.dcMotor.get("transfer"); } catch (Exception ignored) {}
        try { gate = hardwareMap.get(Servo.class, "gate"); } catch (Exception ignored) {}
        try { hood = hardwareMap.get(Servo.class, "hood"); } catch (Exception ignored) {}
        turretServo1 = getServoWithFallback("turret", "turret1", "turretleft", "turretLeft");
        turretServo2 = getServoWithFallback("turret2", "turretright", "turretRight");

        if (turretServo1 != null) {
            turretServo1.setDirection(Servo.Direction.FORWARD);
            turretServo1.setPosition(TURRET_FIXED_POS);
        }
        if (turretServo2 != null) {
            turretServo2.setDirection(Servo.Direction.FORWARD);
            turretServo2.setPosition(TURRET_FIXED_POS);
        }

        if (gate != null) gate.setPosition(GATE_CLOSED);
        if (hood != null) hood.setPosition(HOOD_UP);

        ControlMode mode = ControlMode.TUNER;
        Pose initialPose = follower.pose();
        goalSelector.update(initialPose.y());
        double initLauncherX = initialPose.x()
                + LAUNCHER_FORWARD_OFFSET_INCHES * Math.cos(initialPose.heading())
                - LAUNCHER_LEFT_OFFSET_INCHES * Math.sin(initialPose.heading());
        double initLauncherY = initialPose.y()
                + LAUNCHER_FORWARD_OFFSET_INCHES * Math.sin(initialPose.heading())
                + LAUNCHER_LEFT_OFFSET_INCHES * Math.cos(initialPose.heading());
        double initDistInches = Math.hypot(goalSelector.x() - initLauncherX, goalSelector.y() - initLauncherY);
        ShotParameters initialShot = (initDistInches >= 20.0 && initDistInches <= 110.0)
                ? simulationLut.get(initDistInches) : null;

        double targetRpm = (initialShot != null) ? initialShot.rpm() : 850.0;
        double activeKp = BioBuzzFlywheelShooter.kP;
        double intakePower = 0.0;
        double transferPower = 0.0;
        double gatePosition = GATE_CLOSED;
        double hoodPosition = (initialShot != null)
                ? Range.clip(initialShot.hoodPosition(), HOOD_MIN_POS, HOOD_MAX_POS) : HOOD_UP;
        if (hood != null) hood.setPosition(hoodPosition);
        boolean autoHood = true;

        boolean feedPending = false;
        boolean tunerFeedActive = false;
        final ElapsedTime feedTimer = new ElapsedTime();
        final ElapsedTime loopTimer = new ElapsedTime();

        // Saved Pedro Pathing Coordinate & RPM Calibration Points
        Pose pose1 = null; double dist1 = -1.0, rpm1 = -1.0, hood1 = -1.0;
        Pose pose2 = null; double dist2 = -1.0, rpm2 = -1.0, hood2 = -1.0;

        boolean lastModeToggle = false;
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;
        boolean lastRB = false, lastLB = false;
        boolean lastA = false, lastB = false, lastX = false, lastY = false;
        boolean lastBack = false;
        boolean lastR3 = false, lastL3 = false;
        boolean lastFeedTrigger = false;
        boolean lastSpinShooter = false;

        telemetry.addLine("=== Pedro Pathing Drive & Flywheel Tuner ===");
        telemetry.addLine("Start (Options) / Touchpad: Toggle TUNER / TELEOP mode");
        telemetry.addLine("\n--- Always Active Controls (Gamepad 1) ---");
        telemetry.addLine("Left Stick: Drive / Strafe | Right Stick X: Turn");
        telemetry.addLine("R2 (hold): Spin Flywheel | L2: Feed (250 ms gate delay)");
        telemetry.addLine("R3 / L3 (Stick Click): RPM +25 / -25");
        telemetry.addLine("Right Stick Y: Move Hood (switches to MANUAL)");
        telemetry.addLine("\n--- TUNER Mode (default) ---");
        telemetry.addLine("D-Pad Up/Down: ±25 RPM | D-Pad Right/Left: ±5 RPM");
        telemetry.addLine("R1 / L1: kP +0.000005 / -0.000005");
        telemetry.addLine("A (Cross): Save Point 1 | B (Circle): Save Point 2");
        telemetry.addLine("X (Square): Clear Points | Y (Triangle): Reset to LUT RPM");
        telemetry.addLine("Back: Toggle Hood AUTO (LUT) / MANUAL");
        telemetry.addLine("L2 (hold): Feed test sample (stops & closes gate on release)");
        telemetry.addLine("\n--- TELEOP Mode ---");
        telemetry.addLine("A (Cross): Collect | X (Square): Transfer | B (Circle): Repel");
        telemetry.addLine("Y (Triangle): Toggle/Confirm CELL");
        telemetry.addLine("D-Pad Up / Down: Hood Up / Down (±0.01 MANUAL)");
        telemetry.addLine("R1: Slow Feed & Close Gate | L1: Stop & Close Gate");
        telemetry.addLine("D-Pad Left: Open Gate | D-Pad Right / Back: Reset Pose");
        telemetry.addLine("L2 (press): Latch feed (stop with L1, R1, or A)");
        telemetry.update();

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = Range.clip(loopTimer.seconds(), 0.0, 0.1);
            loopTimer.reset();
            follower.update();
            Pose pose = follower.pose();
            goalSelector.update(pose.y());

            // 1. Live Mecanum Drivetrain Control
            double fwd = -gamepad1.left_stick_y;
            double str = gamepad1.left_stick_x;
            double rot = gamepad1.right_stick_x;
            drivetrain.drive(fwd, str, rot);

            double launcherX = pose.x()
                    + LAUNCHER_FORWARD_OFFSET_INCHES * Math.cos(pose.heading())
                    - LAUNCHER_LEFT_OFFSET_INCHES * Math.sin(pose.heading());
            double launcherY = pose.y()
                    + LAUNCHER_FORWARD_OFFSET_INCHES * Math.sin(pose.heading())
                    + LAUNCHER_LEFT_OFFSET_INCHES * Math.cos(pose.heading());
            double distInches = Math.hypot(goalSelector.x() - launcherX, goalSelector.y() - launcherY);

            // Dynamic hood lookup from simulation LUT when inside 20-110 in range
            ShotParameters simulatedShot = null;
            if (distInches >= 20.0 && distInches <= 110.0) {
                simulatedShot = simulationLut.get(distInches);
                if (autoHood) {
                    hoodPosition = Range.clip(simulatedShot.hoodPosition(), HOOD_MIN_POS, HOOD_MAX_POS);
                }
            }

            // Read button states & compute rising edges
            boolean modeToggle = gamepad1.touchpad || (gamepad1.start && !gamepad1.a && !gamepad1.b);
            boolean modeTogglePressed = modeToggle && !lastModeToggle;
            lastModeToggle = modeToggle;

            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean right = gamepad1.dpad_right;
            boolean left = gamepad1.dpad_left;
            boolean upPressed = up && !lastUp;
            boolean downPressed = down && !lastDown;
            boolean rightPressed = right && !lastRight;
            boolean leftPressed = left && !lastLeft;
            lastUp = up; lastDown = down; lastRight = right; lastLeft = left;

            boolean rb = gamepad1.right_bumper;
            boolean lb = gamepad1.left_bumper;
            boolean rbPressed = rb && !lastRB;
            boolean lbPressed = lb && !lastLB;
            lastRB = rb; lastLB = lb;

            boolean btnA = gamepad1.a;
            boolean btnB = gamepad1.b;
            boolean btnX = gamepad1.x;
            boolean btnY = gamepad1.y;
            boolean aPressed = btnA && !lastA;
            boolean bPressed = btnB && !lastB;
            boolean xPressed = btnX && !lastX;
            boolean yPressed = btnY && !lastY;
            lastA = btnA; lastB = btnB; lastX = btnX; lastY = btnY;

            boolean back = gamepad1.back;
            boolean backPressed = back && !lastBack;
            lastBack = back;

            boolean r3 = gamepad1.right_stick_button;
            boolean l3 = gamepad1.left_stick_button;
            boolean r3Pressed = r3 && !lastR3;
            boolean l3Pressed = l3 && !lastL3;
            lastR3 = r3; lastL3 = l3;

            if (modeTogglePressed) {
                mode = (mode == ControlMode.TUNER) ? ControlMode.TELEOP : ControlMode.TUNER;
                if (tunerFeedActive) {
                    feedPending = false;
                    tunerFeedActive = false;
                    intakePower = 0.0;
                    transferPower = 0.0;
                    gatePosition = GATE_CLOSED;
                }
            }

            // Always-active R3/L3 live RPM trim (matches TeleOp)
            if (r3Pressed) targetRpm += 25.0;
            if (l3Pressed) targetRpm -= 25.0;

            // Always-active Right Stick Y manual hood control (up = steeper/lower pos, down = flatter/higher pos)
            if (Math.abs(gamepad1.right_stick_y) > HOOD_STICK_DEADZONE) {
                autoHood = false;
                hoodPosition = Range.clip(
                        hoodPosition + gamepad1.right_stick_y * HOOD_STICK_SPEED * dt,
                        HOOD_MIN_POS, HOOD_MAX_POS);
            }

            boolean canFeedSide = goalSelector.isRobotOnSelectedCellSide(pose.y());

            // 2. Mode-specific button bindings
            if (mode == ControlMode.TUNER) {
                if (upPressed) targetRpm += 25.0;
                if (downPressed) targetRpm -= 25.0;
                if (rightPressed) targetRpm += 5.0;
                if (leftPressed) targetRpm -= 5.0;

                if (rbPressed) activeKp += 0.000005;
                if (lbPressed) activeKp = Math.max(0.0, activeKp - 0.000005);
                shooter.setKp(activeKp);

                if (aPressed) {
                    pose1 = new Pose(pose.x(), pose.y(), pose.heading());
                    dist1 = distInches;
                    rpm1 = targetRpm;
                    hood1 = hoodPosition;
                }
                if (bPressed) {
                    pose2 = new Pose(pose.x(), pose.y(), pose.heading());
                    dist2 = distInches;
                    rpm2 = targetRpm;
                    hood2 = hoodPosition;
                }
                if (xPressed) {
                    pose1 = null; dist1 = -1.0; rpm1 = -1.0; hood1 = -1.0;
                    pose2 = null; dist2 = -1.0; rpm2 = -1.0; hood2 = -1.0;
                }
                if (yPressed) {
                    targetRpm = (simulatedShot != null) ? simulatedShot.rpm() : 850.0;
                }
                if (backPressed) {
                    autoHood = !autoHood;
                    if (autoHood && simulatedShot != null) {
                        hoodPosition = Range.clip(simulatedShot.hoodPosition(), HOOD_MIN_POS, HOOD_MAX_POS);
                    }
                }
            } else {
                // TELEOP mode — mirrors BioBuzzAllianceFireControlTeleOp (+ D-Pad Up/Down manual hood step)
                if (upPressed) {
                    autoHood = false;
                    hoodPosition = Range.clip(hoodPosition - HOOD_STEP, HOOD_MIN_POS, HOOD_MAX_POS);
                }
                if (downPressed) {
                    autoHood = false;
                    hoodPosition = Range.clip(hoodPosition + HOOD_STEP, HOOD_MIN_POS, HOOD_MAX_POS);
                }
                if (aPressed) {
                    intakePower = 1.0;
                    transferPower = 1.0;
                    feedPending = false;
                    tunerFeedActive = false;
                }
                if (xPressed) {
                    intakePower = 0.0;
                    transferPower = -1.0;
                }
                if (bPressed) {
                    intakePower = -1.0;
                    transferPower = 1.0;
                }
                if (yPressed) {
                    goalSelector.toggleUpperCellUp();
                }
                if (rbPressed) {
                    intakePower = 1.0;
                    transferPower = -0.8;
                    gatePosition = GATE_CLOSED;
                }
                if (lbPressed) {
                    intakePower = 0.0;
                    transferPower = 0.0;
                    gatePosition = GATE_CLOSED;
                    feedPending = false;
                    tunerFeedActive = false;
                }
                if (leftPressed) {
                    gatePosition = GATE_OPEN;
                }
                if (rightPressed || backPressed) {
                    follower.setPose(goalSelector.isRedAlliance() ? START_RED : START_BLUE);
                }
            }

            if (hood != null) hood.setPosition(hoodPosition);

            // 3. Apply target RPM and update standalone flywheel controller every loop
            targetRpm = shooter.setManualTargetRpm(targetRpm);
            boolean spinShooter = (gamepad1.right_trigger > 0.2) || gamepad1.right_trigger_pressed;
            if (spinShooter != lastSpinShooter) {
                shooter.setSpinning(spinShooter).schedule();
                lastSpinShooter = spinShooter;
            }
            shooter.update();

            // 4. L2 Feed with 250 ms gate-open delay and field-side interlock
            boolean feedTrigger = (gamepad1.left_trigger > 0.2) || gamepad1.left_trigger_pressed;
            boolean feedJustPressed = feedTrigger && !lastFeedTrigger;
            lastFeedTrigger = feedTrigger;

            if (feedJustPressed && !feedPending && canFeedSide) {
                gatePosition = GATE_OPEN;
                feedTimer.reset();
                feedPending = true;
                tunerFeedActive = (mode == ControlMode.TUNER);
            }
            if ((feedPending || tunerFeedActive) && !canFeedSide) {
                feedPending = false;
                tunerFeedActive = false;
                intakePower = 0.0;
                transferPower = 0.0;
                gatePosition = GATE_CLOSED;
            }
            if (tunerFeedActive && !feedTrigger) {
                feedPending = false;
                tunerFeedActive = false;
                intakePower = 0.0;
                transferPower = 0.0;
                gatePosition = GATE_CLOSED;
            }
            if (feedPending && feedTimer.milliseconds() >= GATE_OPEN_DELAY_MS) {
                intakePower = 1.0;
                transferPower = -1.0;
                feedPending = false;
            }

            if (gate != null) gate.setPosition(gatePosition);
            if (intake != null) intake.setPower(intakePower);
            if (transfer != null) transfer.setPower(transferPower);
            if (turretServo1 != null) turretServo1.setPosition(TURRET_FIXED_POS);
            if (turretServo2 != null) turretServo2.setPosition(TURRET_FIXED_POS);

            // 5. Real-Time Telemetry & Model Calculation
            double currentRpm = shooter.getCurrentRpm();
            double rawVel = shooter.getRawVelocity();
            double effectiveTargetRpm = shooter.getTargetRpm();
            double errorRpm = effectiveTargetRpm - currentRpm;

            telemetry.addData("Control Mode", "%s (Start/Touchpad to toggle)", mode.name());
            telemetry.addData("Shooter Status", spinShooter ? "SPINNING" : "STOPPED");
            telemetry.addData("Requested RPM", "%.1f", targetRpm);
            telemetry.addData("Target RPM", "%.1f", effectiveTargetRpm);
            telemetry.addData("Current RPM", "%.1f", currentRpm);
            telemetry.addData("RPM Error", "%+.1f", errorRpm);
            telemetry.addData("Raw Velocity (deg/s)", "%.1f", rawVel);
            telemetry.addData("Active kP", "%.6f", activeKp);
            telemetry.addData("Motor Power (voltage compensated)", "%.3f", shooter.getPower());
            telemetry.addData("Active kV", "%.6f", shooter.getKv());
            telemetry.addData("Battery Voltage", "%.2f V", shooter.getVoltage());
            telemetry.addData("Intake / Transfer / Gate", "%.1f / %.1f / %.2f", intakePower, transferPower, gatePosition);
            double hoodAngleDeg = ShotLUT.launchAngleForHoodPosition(hoodPosition);
            telemetry.addData("Hood Position", "%.3f (%s | ~%.1f° | 0.00=95°, 0.40=60°)",
                    hoodPosition, autoHood ? "AUTO LUT" : "MANUAL", hoodAngleDeg);
            telemetry.addData("Current Pose", "X=%.1f in, Y=%.1f in, Heading=%.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Selected CELL", goalSelector.selectedCellLabel());
            telemetry.addData("Feed interlock", canFeedSide ? (feedPending ? "opening gate..." : "ready") : "blocked: wrong field side");
            telemetry.addData("Launcher distance from goal", "%.1f in", distInches);
            if (simulatedShot != null) {
                telemetry.addData("Simulated shot at distance", "%.0f RPM | hood %.3f",
                        simulatedShot.rpm(), simulatedShot.hoodPosition());
            } else {
                telemetry.addData("Simulated shot at distance", "outside 20-110 in LUT range");
            }

            telemetry.addLine("\n--- Saved Pedro Pathing Calibration Points ---");
            if (pose1 != null) {
                telemetry.addData("Point 1 (Near)", "X=%.1f, Y=%.1f, H=%.0f° | Dist=%.1f in -> RPM=%.0f, Hood=%.3f",
                        pose1.x(), pose1.y(), Math.toDegrees(pose1.heading()), dist1, rpm1, hood1);
            } else {
                telemetry.addLine("Point 1 (Near): [TUNER mode: Press A to save]");
            }

            if (pose2 != null) {
                telemetry.addData("Point 2 (Far)", "X=%.1f,Y=%.1f, H=%.0f° | Dist=%.1f in -> RPM=%.0f, Hood=%.3f",
                        pose2.x(), pose2.y(), Math.toDegrees(pose2.heading()), dist2, rpm2, hood2);
            } else {
                telemetry.addLine("Point 2 (Far):  [TUNER mode: Press B to save]");
            }

            if (pose1 != null && pose2 != null && Math.abs(dist2 - dist1) > 1.0) {
                double slope = (rpm2 - rpm1) / (dist2 - dist1);
                double intercept = rpm1 - slope * dist1;

                telemetry.addLine("\n=== CALCULATED SHOT FIT ===");
                telemetry.addData("Formula", "RPM = %.4f * dist + %.2f", slope, intercept);
                telemetry.addData("ShotLUT.java slope", "%.5f", slope);
                telemetry.addData("ShotLUT.java intercept", "%.2f", intercept);
            }

            telemetry.addLine("\n--- Controls (Gamepad 1) ---");
            telemetry.addLine("Start/Touchpad: Toggle TUNER / TELEOP");
            telemetry.addLine("Left Stick: Drive/Strafe | Right Stick X: Turn");
            telemetry.addLine("Right Stick Y: Move Hood (MANUAL) | R2 (hold): Spin | R3/L3: ±25 RPM");
            if (mode == ControlMode.TUNER) {
                telemetry.addLine("L2 (hold): Feed (250 ms gate delay, stops on release)");
                telemetry.addLine("D-Pad U/D: ±25 RPM | D-Pad R/L: ±5 RPM | Back: Hood AUTO/MANUAL");
                telemetry.addLine("R1 / L1: kP +0.000005 / -0.000005");
                telemetry.addLine("A: Save Point 1 | B: Save Point 2 | X: Clear | Y: Reset to LUT RPM");
            } else {
                telemetry.addLine("L2 (press): Latch feed (250 ms delay; stop w/ L1, R1, A)");
                telemetry.addLine("D-Pad U/D: Hood ±0.01 (MANUAL) | D-Pad Left: Open Gate");
                telemetry.addLine("A: Collect | X: Transfer | B: Repel | Y: Toggle CELL");
                telemetry.addLine("R1: Slow Feed & Close Gate | L1: Stop & Close Gate");
                telemetry.addLine("D-Pad Right / Back: Reset Pose");
            }

            telemetry.update();
            idle();
        }

        shooter.setSpinning(false).schedule();
        shooter.update();
        drivetrain.drive(0, 0, 0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (gate != null) gate.setPosition(GATE_CLOSED);
    }

    private Servo getServoWithFallback(String... names) {
        for (String name : names) {
            try {
                Servo servo = hardwareMap.get(Servo.class, name);
                if (servo != null) return servo;
            } catch (Exception ignored) {}
        }
        return null;
    }
}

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

import org.firstinspires.ftc.teamcode.Season.Auto.pedro.Constants;
import org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1.Drivetrain;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzFlywheelShooter;
import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzGoalSelector;
import org.firstinspires.ftc.teamcode.firecontrol.ShotLUT;
import org.firstinspires.ftc.teamcode.firecontrol.ShotParameters;

/**
 * Diagnostic & Calibration OpMode with live Pedro Pathing driving to tune Flywheel RPM,
 * record exact field coordinates (X, Y, Heading), and calculate distance-to-RPM fit models.
 *
 * Controls (Gamepad 1):
 * - Left Stick: Drive robot (Translate Forward/Backward & Strafe Left/Right)
 * - Right Stick X: Turn robot (Rotate Left/Right)
 * - Right Trigger (hold): Spin flywheel at target RPM
 * - Left Trigger (hold): Feed sample only while on the selected CELL's field half
 * - D-Pad Up / Down: Adjust target RPM (±25 RPM coarse)
 * - D-Pad Right / Left: Adjust target RPM (±5 RPM fine)
 * - Right Bumper / Left Bumper: Adjust kP feedback gain (±0.000005)
 * - Button A: Save Calibration Point 1 (Current X, Y, Heading, Distance, RPM)
 * - Button B: Save Calibration Point 2 (Current X, Y, Heading, Distance, RPM)
 * - Button X: Clear saved calibration points
 * - Button Y: Reset RPM to default (1350 RPM)
 */
@TeleOp(name = "Fire Control Flywheel Distance Tuner")
public class BioBuzzFlywheelTuner extends LinearOpMode {
    private static final double LAUNCHER_FORWARD_OFFSET_INCHES = -1.43995; // -36.574625 mm
    private static final double LAUNCHER_LEFT_OFFSET_INCHES = 0.0;

    private BioBuzzFlywheelShooter shooter;
    private Drivetrain drivetrain;
    private BioBuzzGoalSelector goalSelector;

    private DcMotor intake;
    private DcMotor transfer;
    private Servo gate;

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        goalSelector = new BioBuzzGoalSelector();
        goalSelector.setAlliance("BLUE");
        ShotLUT simulationLut = ShotLUT.createBioBuzzDefaultTable();

        drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);

        shooter = new BioBuzzFlywheelShooter();
        shooter.init(hardwareMap, follower, goalSelector);

        try { intake = hardwareMap.dcMotor.get("intake"); } catch (Exception ignored) {}
        try { transfer = hardwareMap.dcMotor.get("transfer"); } catch (Exception ignored) {}
        try { gate = hardwareMap.get(Servo.class, "gate"); } catch (Exception ignored) {}

        double targetRpm = 1350.0;
        double activeKp = BioBuzzFlywheelShooter.kP;

        // Saved Pedro Pathing Coordinate & RPM Calibration Points
        Pose pose1 = null; double dist1 = -1.0, rpm1 = -1.0;
        Pose pose2 = null; double dist2 = -1.0, rpm2 = -1.0;

        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;
        boolean lastRB = false, lastLB = false;
        boolean lastA = false, lastB = false, lastX = false, lastY = false, lastBack = false;
        boolean lastSpinShooter = false;

        telemetry.addLine("=== Pedro Pathing Drive & Flywheel Tuner ===");
        telemetry.addLine("Left Stick: Move | Right Stick X: Turn");
        telemetry.addLine("Right Trigger: Spin Flywheel | Left Trigger: Feed Test Sample");
        telemetry.addLine("D-Pad Up/Down: ±25 RPM | Right/Left: ±5 RPM");
        telemetry.addLine("R1/L1 Bumpers: Adjust kP Gain");
        telemetry.addLine("A: Save Point 1 | B: Save Point 2 | X: Clear | Y: Reset RPM");
        telemetry.addLine("Back: Toggle which CELL is facing up");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            follower.update();
            Pose pose = follower.pose();
            boolean back = gamepad1.back;
            if (back && !lastBack) goalSelector.toggleUpperCellUp();
            lastBack = back;

            // 1. Live Pedro Pathing Mecanum Drivetrain Control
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

            // 2. Edge-Triggered RPM Adjustments
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean right = gamepad1.dpad_right;
            boolean left = gamepad1.dpad_left;

            if (up && !lastUp) targetRpm += 25.0;
            if (down && !lastDown) targetRpm -= 25.0;
            if (right && !lastRight) targetRpm += 5.0;
            if (left && !lastLeft) targetRpm -= 5.0;
            lastUp = up; lastDown = down; lastRight = right; lastLeft = left;

            // 3. kP Gain Adjustment via R1/L1 Bumpers
            boolean rb = gamepad1.right_bumper;
            boolean lb = gamepad1.left_bumper;
            if (rb && !lastRB) activeKp += 0.000005;
            if (lb && !lastLB) activeKp = Math.max(0.0, activeKp - 0.000005);
            lastRB = rb; lastLB = lb;
            shooter.setKp(activeKp);

            // 4. Save Coordinate & Calibration Points (Buttons A / B / X / Y)
            boolean btnA = gamepad1.a;
            boolean btnB = gamepad1.b;
            boolean btnX = gamepad1.x;
            boolean btnY = gamepad1.y;

            if (btnA && !lastA) {
                pose1 = new Pose(pose.x(), pose.y(), pose.heading());
                dist1 = distInches;
                rpm1 = targetRpm;
            }
            if (btnB && !lastB) {
                pose2 = new Pose(pose.x(), pose.y(), pose.heading());
                dist2 = distInches;
                rpm2 = targetRpm;
            }
            if (btnX && !lastX) {
                pose1 = null; dist1 = -1.0; rpm1 = -1.0;
                pose2 = null; dist2 = -1.0; rpm2 = -1.0;
            }
            if (btnY && !lastY) {
                targetRpm = 1350.0;
            }
            lastA = btnA; lastB = btnB; lastX = btnX; lastY = btnY;

            // 5. Apply the selected RPM and update the standalone mechanism every loop.
            targetRpm = shooter.setManualTargetRpm(targetRpm);
            boolean spinShooter = gamepad1.right_trigger > 0.2;
            if (spinShooter != lastSpinShooter) {
                shooter.setSpinning(spinShooter).schedule();
                lastSpinShooter = spinShooter;
            }
            shooter.update();

            // Trigger Flywheel & Test Feeding Control
            boolean feedRequested = gamepad1.left_trigger > 0.2;
            boolean feedRing = feedRequested && goalSelector.isRobotOnSelectedCellSide(pose.y());
            if (gate != null) gate.setPosition(feedRing ? 0.0 : 0.25);
            if (intake != null) intake.setPower(feedRing ? 1.0 : 0.0);
            if (transfer != null) transfer.setPower(feedRing ? -1.0 : 0.0);

            // 6. Real-Time Telemetry & Model Calculation
            double currentRpm = shooter.getCurrentRpm();
            double rawVel = shooter.getRawVelocity();
            double effectiveTargetRpm = shooter.getTargetRpm();
            double errorRpm = effectiveTargetRpm - currentRpm;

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
            telemetry.addData("Current Pose", "X=%.1f in, Y=%.1f in, Heading=%.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Selected CELL", goalSelector.selectedCellLabel());
            telemetry.addData("Feed interlock", goalSelector.isRobotOnSelectedCellSide(pose.y()) ? "ready" : "blocked: wrong field side");
            telemetry.addData("Launcher distance from goal", "%.1f in", distInches);
            if (distInches >= 20.0 && distInches <= 110.0) {
                ShotParameters simulatedShot = simulationLut.get(distInches);
                telemetry.addData("Simulated shot at distance", "%.0f RPM | hood %.3f",
                        simulatedShot.rpm(), simulatedShot.hoodPosition());
            } else {
                telemetry.addData("Simulated shot at distance", "outside 20-110 in LUT range");
            }

            telemetry.addLine("\n--- Saved Pedro Pathing Calibration Points ---");
            if (pose1 != null) {
                telemetry.addData("Point 1 (Near)", "X=%.1f, Y=%.1f, H=%.0f° | Dist=%.1f in -> RPM=%.0f",
                        pose1.x(), pose1.y(), Math.toDegrees(pose1.heading()), dist1, rpm1);
            } else {
                telemetry.addLine("Point 1 (Near): [Drive to position & Press A to save]");
            }

            if (pose2 != null) {
                telemetry.addData("Point 2 (Far)", "X=%.1f,Y=%.1f, H=%.0f° | Dist=%.1f in -> RPM=%.0f",
                        pose2.x(), pose2.y(), Math.toDegrees(pose2.heading()), dist2, rpm2);
            } else {
                telemetry.addLine("Point 2 (Far):  [Drive to position & Press B to save]");
            }

            if (pose1 != null && pose2 != null && Math.abs(dist2 - dist1) > 1.0) {
                double slope = (rpm2 - rpm1) / (dist2 - dist1);
                double intercept = rpm1 - slope * dist1;

                telemetry.addLine("\n=== CALCULATED SHOT FIT ===");
                telemetry.addData("Formula", "RPM = %.4f * dist + %.2f", slope, intercept);
                telemetry.addData("ShotLUT.java slope", "%.5f", slope);
                telemetry.addData("ShotLUT.java intercept", "%.2f", intercept);
            }

            telemetry.update();
            idle();
        }

        shooter.setSpinning(false).schedule();
        shooter.update();
        drivetrain.drive(0, 0, 0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
    }
}

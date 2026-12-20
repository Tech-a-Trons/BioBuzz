/*
 * BioBuzzTurretServoTuner.java - 360-Degree Servo Turret Position Tuner
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol.TurretTeleops;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.firecontrol.BioBuzzTurret;

/**
 * Manual position tuner for the 360-degree Fire Control turret servo(s).
 *
 * Driver Controls (Gamepad 1):
 * - D-Pad Up / Down: Coarse adjustment (±0.05)
 * - D-Pad Right / Left: Fine adjustment (±0.01)
 * - Button X: Reset to Front (0.53 / 0 deg)
 * - Button Y: Jump to MIN (0.05 / -180 deg)
 * - Button A: Jump to MAX (1.00 / +180 deg)
 * - Button B: Jump to Center (0.53)
 */
@TeleOp(name = "Fire Control Turret Servo Tuner")
public class BioBuzzTurretServoTuner extends LinearOpMode {
    private static final int COARSE_STEP = 5; // 0.05
    private static final int FINE_STEP = 1;   // 0.01
    private static final int MAX_STEPS = 100; // 1.00

    @Override
    public void runOpMode() throws InterruptedException {
        Servo servo1 = getServoWithFallback("turret", "turret1", "turretleft", "turretLeft");
        Servo servo2 = getServoWithFallback("turret2", "turretright", "turretRight");

        if (servo1 != null) servo1.setDirection(Servo.Direction.FORWARD);
        if (servo2 != null) servo2.setDirection(Servo.Direction.FORWARD);

        int steps = 53; // Default straight ahead (0.53)
        boolean lastUp = false, lastDown = false, lastRight = false, lastLeft = false;

        setServos(servo1, servo2, steps / 100.0);

        telemetry.addLine("=== 360° Turret Servo Tuner ===");
        telemetry.addLine("D-pad up/down: ±0.05 coarse");
        telemetry.addLine("D-pad right/left: ±0.01 fine");
        telemetry.addLine("X / B = 0.53 (Front) | Y = 0.05 (-180°) | A = 1.00 (+180°)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean right = gamepad1.dpad_right;
            boolean left = gamepad1.dpad_left;

            if (up && !lastUp) steps += COARSE_STEP;
            if (down && !lastDown) steps -= COARSE_STEP;
            if (right && !lastRight) steps += FINE_STEP;
            if (left && !lastLeft) steps -= FINE_STEP;
            lastUp = up;
            lastDown = down;
            lastRight = right;
            lastLeft = left;

            if (gamepad1.x || gamepad1.b) steps = 53; // Front / Center (0.53)
            if (gamepad1.y) steps = 5;  // Min (-180 deg = 0.05)
            if (gamepad1.a) steps = MAX_STEPS; // Max (+180 deg = 1.00)

            steps = Math.max(0, Math.min(steps, MAX_STEPS));
            double position = steps / 100.0;

            setServos(servo1, servo2, position);

            // Estimate angle corresponding to this position
            double approxDeg = (position - BioBuzzTurret.SERVO_CENTER_POS) / (1.00 - BioBuzzTurret.SERVO_CENTER_POS) * 180.0;

            telemetry.addData("Turret Servo Command", "%.2f", position);
            telemetry.addData("Approximate Turret Angle", "%.1f deg", approxDeg);
            if (servo1 != null) telemetry.addData("Servo 1 position", "%.2f", servo1.getPosition());
            if (servo2 != null) telemetry.addData("Servo 2 position", "%.2f", servo2.getPosition());
            telemetry.addLine("\nRecord position values for BioBuzzTurret.SERVO_LUT points.");
            telemetry.update();
            idle();
        }
    }

    private Servo getServoWithFallback(String... names) {
        for (String name : names) {
            try {
                Servo s = hardwareMap.get(Servo.class, name);
                if (s != null) return s;
            } catch (Exception ignored) {}
        }
        return null;
    }

    private void setServos(Servo s1, Servo s2, double position) {
        if (s1 != null) s1.setPosition(position);
        if (s2 != null) s2.setPosition(position);
    }
}

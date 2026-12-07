package org.firstinspires.ftc.teamcode.Personal.Niranjan;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "FlywheelRpmTest")
public class FlywheelRpmTeleOp extends LinearOpMode {

    // ---- Constants (same tuning as FlywheelShooter) ----
    private static final double kS = 0.1;
    private static final double kV = 0.000027;   // power per deg/sec
    private static final double kP = 0.00007;
    private static final double kI = 0.0;
    private static final double kD = 0.0;
    private static final double MAX_INTEGRAL = 0.3;

    private static final double TARGET_RPM = 1010;
    private static final double DEG_PER_SEC_PER_RPM = 6.0;
    private static final double TRIGGER_THRESHOLD = 0.5;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx motorLeft = hardwareMap.get(DcMotorEx.class, "outtakeleft");   // has encoder
        DcMotorEx motorRight = hardwareMap.get(DcMotorEx.class, "outtakeright"); // follower

        // Right motor reversed so both spin the same way for the same power
        motorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        motorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double integral = 0;
        double lastError = 0;
        ElapsedTime timer = new ElapsedTime();

        waitForStart();
        if (isStopRequested()) return;
        timer.reset();

        while (opModeIsActive()) {
            double dt = timer.seconds();
            timer.reset();

            // Signed target: right trigger = +1010, left trigger = -1010, none = 0
            double targetRpm = 0;
            if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
                targetRpm = TARGET_RPM;
            } else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
                targetRpm = -TARGET_RPM;
            }

            // Signed measured velocity from the left motor's encoder
            double currentDegPerSec = motorLeft.getVelocity(AngleUnit.DEGREES);
            double currentRpm = currentDegPerSec / DEG_PER_SEC_PER_RPM;

            double power = 0;
            if (targetRpm != 0) {
                double targetDegPerSec = targetRpm * DEG_PER_SEC_PER_RPM;
                double error = targetDegPerSec - currentDegPerSec;

                if (dt > 0) {
                    integral += error * dt * kI;
                    integral = Range.clip(integral, -MAX_INTEGRAL, MAX_INTEGRAL);
                }
                double derivative = (dt > 0) ? (error - lastError) / dt : 0;
                lastError = error;

                // kS follows the direction of the target
                double feedforward = Math.signum(targetDegPerSec) * kS + kV * targetDegPerSec;
                power = feedforward + kP * error + integral + kD * derivative;
                power = Range.clip(power, -1, 1);
            } else {
                integral = 0;
                lastError = 0;
            }

            motorLeft.setPower(power);
            motorRight.setPower(power);

            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Current RPM", "%.1f", currentRpm);
            telemetry.addData("Raw velocity (deg/s)", "%.1f", currentDegPerSec);
            telemetry.addData("Power", "%.3f", power);
            telemetry.update();
        }

        motorLeft.setPower(0);
        motorRight.setPower(0);
    }
}
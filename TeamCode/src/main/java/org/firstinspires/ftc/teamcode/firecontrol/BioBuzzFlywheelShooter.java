/*
 * BioBuzzFlywheelShooter.java - Dual-Motor Flywheel Shooter integrated with BioBuzz Fire Control SOTM
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import dev.nextftc.robot.Mechanism;

/**
 * Runs the two flywheel motors (outtakeleft and outtakeright) from an SOTM distance-based RPM target,
 * with voltage compensation and encoder feedback.
 */
public class BioBuzzFlywheelShooter implements Mechanism {
    public static double kS = 0.1; // Base power to overcome static friction; tune for flywheel startup
    public static double kV = 0.0004; // Feedforward power per target degree/second
    public static double kP = 0.000089; // Feedback power per degree/second of velocity error

    public void setKp(double kp) { kP = kp; }
    public void setKv(double kv) { kV = kv; }
    public void setKs(double ks) { kS = ks; }
    public double getKp() { return kP; }
    public double getKv() { return kV; }
    public double getKs() { return kS; }

    private static final double REF_VOLTAGE = 12.6; // Voltage where the RPM lookup needs no correction
    private static final double RPM_PER_VOLT = -30; // RPM correction per volt away from REF_VOLTAGE
    private static final double VOLTAGE_READ_PERIOD = 1.0; // Battery voltage refresh interval (seconds)

    private static final double ABS_MIN_RPM = 850; // Lowest permitted flywheel target
    private static final double ABS_MAX_RPM = 1550; // Highest permitted flywheel target
    private static final double DEFAULT_RPM = 1350; // Fallback target when no valid shot solution is available
    private static final double DEG_PER_SEC_PER_RPM = 6.0; // Convert motor encoder degrees/second to RPM

    private static final double VELOCITY_SCALE = 1.0; // Scale encoder velocity if the encoder reports a geared value
    private static final double LEFT_SIGN = -1; // Direction sign for left outtake motor
    private static final double RIGHT_SIGN = -1; // Direction sign for right outtake motor

    private DcMotorEx motorLeft;
    private DcMotorEx motorRight;
    private Follower follower;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFireControl fireControl;
    private boolean enabled = false;
    private double lastWritten = 2.0;

    private VoltageSensor voltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double voltage = REF_VOLTAGE;

    private Double manualTargetRpm;
    private double targetRpm = DEFAULT_RPM, currentRpm = 0, rawDegPerSec = 0, power = 0;

    public void init(HardwareMap hardwareMap, Follower follower, BioBuzzGoalSelector goalSelector) {
        this.follower = follower;
        this.goalSelector = goalSelector;
        this.fireControl = new BioBuzzFireControl();

        motorLeft = getMotorWithFallback(hardwareMap, "outtakeleft", "outtakeLeft", "outtake1", "outtake");
        motorRight = getMotorWithFallback(hardwareMap, "outtakeright", "outtakeRight", "outtake2");

        if (motorLeft != null) {
            try { motorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); } catch (Exception ignored) {}
            motorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        if (motorRight != null) {
            try { motorRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER); } catch (Exception ignored) {}
            motorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            voltageSensor = hardwareMap.voltageSensor.iterator().next();
            voltage = voltageSensor.getVoltage();
        }
        voltageTimer.reset();
        loopTimer.reset();
    }

    private DcMotorEx getMotorWithFallback(HardwareMap hwMap, String... names) {
        for (String name : names) {
            try {
                DcMotorEx m = hwMap.get(DcMotorEx.class, name);
                if (m != null) return m;
            } catch (Exception ignored) {}
        }
        return null;
    }

    public void setFireControl(BioBuzzFireControl fireControl) {
        this.fireControl = fireControl;
    }

    /** Sets a manual base RPM target. Voltage compensation and safety limits still apply. */
    public double setManualTargetRpm(double rpm) {
        if (!Double.isFinite(rpm)) throw new IllegalArgumentException("rpm must be finite");
        manualTargetRpm = Range.clip(rpm, ABS_MIN_RPM, ABS_MAX_RPM);
        return manualTargetRpm;
    }

    /** Returns target selection to automatic fire-control RPM calculation. */
    public void clearManualTargetRpm() {
        manualTargetRpm = null;
    }

    public Command setSpinning(boolean on) {
        return instant(() -> enabled = on);
    }

    private double voltageOffsetRpm() {
        if (voltageSensor != null && voltageTimer.seconds() > VOLTAGE_READ_PERIOD) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        return (voltage - REF_VOLTAGE) * RPM_PER_VOLT;
    }

    @Override
    public void periodic() {
        Mechanism.super.periodic();
        update(null);
    }

    public void update() {
        update(null);
    }

    public void update(BioBuzzFireControl.Solution providedSolution) {
        if (motorLeft == null && motorRight == null) return;

        double velocityDegPerSec = 0;
        if (motorLeft != null) {
            velocityDegPerSec = motorLeft.getVelocity(AngleUnit.DEGREES);
        } else {
            velocityDegPerSec = motorRight.getVelocity(AngleUnit.DEGREES);
        }

        rawDegPerSec = velocityDegPerSec * VELOCITY_SCALE;
        double currentDegPerSec = Math.abs(rawDegPerSec);
        currentRpm = currentDegPerSec / DEG_PER_SEC_PER_RPM;

        if (!enabled) {
            power = 0;
            write(0);
            return;
        }

        double dt = loopTimer.seconds();
        loopTimer.reset();

        double calculatedRpm = DEFAULT_RPM;

        if (manualTargetRpm != null) {
            calculatedRpm = manualTargetRpm;
        } else if (providedSolution != null && providedSolution.isValid()) {
            calculatedRpm = providedSolution.rpm();
        } else {
            Pose pose = follower == null ? null : follower.pose();
            if (pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())) {
                double goalX = (goalSelector != null) ? goalSelector.x() : 58.0;
                double goalY = (goalSelector != null) ? goalSelector.y() : 82.0;

                BioBuzzFireControl.Solution solution = (fireControl != null) ? fireControl.calculate(
                        pose, dt, goalX, goalY, 8.0, 0.0
                ) : null;

                if (solution != null && solution.isValid()) {
                    calculatedRpm = solution.rpm();
                } else {
                    double dist = Math.hypot(goalX - pose.x(), goalY - pose.y());
                    calculatedRpm = 2.66667 * dist + 871.49;
                }
            }
        }

        // Compensate the lookup target for battery sag, then keep it inside safe tuned limits.
        double rpmWithVoltage = calculatedRpm + voltageOffsetRpm();
        targetRpm = Range.clip(rpmWithVoltage, ABS_MIN_RPM, ABS_MAX_RPM);

        // Combine static/feedforward terms with velocity error feedback for motor power.
        double targetDegPerSec = targetRpm * DEG_PER_SEC_PER_RPM;
        double error = targetDegPerSec - currentDegPerSec;
        power = Range.clip(kS + kV * targetDegPerSec + kP * error, 0, 1);
        write(power);
    }

    private void write(double p) {
        if (Math.abs(p - lastWritten) > 0.002 || (p == 0 && lastWritten != 0)) {
            if (motorLeft != null) motorLeft.setPower(LEFT_SIGN * p);
            if (motorRight != null) motorRight.setPower(RIGHT_SIGN * p);
            lastWritten = p;
        }
    }

    public boolean isSpinning()   { return enabled; }
    public boolean atSpeed()      { return enabled && Math.abs(targetRpm - currentRpm) < 0.10 * targetRpm; }
    public double getTargetRpm()  { return targetRpm; }
    public double getCurrentRpm() { return currentRpm; }
    public double getRawVelocity(){ return rawDegPerSec; }
    public double getPower()      { return power; }
    public double getVoltage()    { return voltage; }
}

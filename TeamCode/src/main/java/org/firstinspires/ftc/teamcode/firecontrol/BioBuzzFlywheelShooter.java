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
 * with encoder feedback. Voltage compensation is disabled.
 */
public class BioBuzzFlywheelShooter implements Mechanism {
    public static double kS = 0.1; // Base power to overcome static friction; tune for flywheel startup
    public static double kV = 0.000028; // Feedforward power per target degree/second; starting value to retune
    public static double kP = 0.00024; // Feedback power per degree/second of velocity error

    public void setKp(double kp) { kP = kp; }
    public void setKv(double kv) { kV = kv; }
    public void setKs(double ks) { kS = ks; }
    public double getKp() { return kP; }
    public double getKv() { return kV; }
    public double getKs() { return kS; }

    private static final double REF_VOLTAGE = 12.6; // Voltage used to calibrate nominal motor power
    private static final double VOLTAGE_READ_PERIOD = 1.0; // Battery voltage refresh interval (seconds)

    private static final double ABS_MIN_RPM = 200; // Allow tuning below 850 RPM down to 0
    private static final double ABS_MAX_RPM = 6000; // Safety ceiling matching simulator search max
    private static final double DEFAULT_RPM = 850; // Fallback target matching simulator search min
    private static final double DEG_PER_SEC_PER_RPM = 6.0; // Convert motor encoder degrees/second to RPM
    private static final ShotLUT DEFAULT_SHOT_LUT = ShotLUT.createBioBuzzDefaultTable();

    private static final double TICKS_PER_REV = 28.0; // bare motor encoder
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

    /**
     * Loads a ShotLUT (e.g. from ProjectileSimulator or ShotLUT.createBioBuzzDefaultTable())
     * into the fire control system and shooter.
     */
    public void loadSimulatorLUT(ShotLUT lut) {
        if (lut != null && !lut.isEmpty() && fireControl != null) {
            fireControl.getShotCalculator().loadShotLUT(lut);
        }
    }

    /**
     * Applies the default simulator ShotLUT (from ProjectileSimulator / ShotLUT) to fire control and shooter.
     */
    public ShotLUT applySimulatorLUT() {
        ShotLUT lut = ShotLUT.createBioBuzzDefaultTable();
        loadSimulatorLUT(lut);
        return lut;
    }

    /**
     * Generates and applies a ShotLUT from custom ProjectileSimulator parameters.
     */
    public ShotLUT applySimulatorParameters(ProjectileSimulator.SimParameters params) {
        ProjectileSimulator sim = new ProjectileSimulator(params);
        ShotLUT lut = sim.generateShotLUT();
        loadSimulatorLUT(lut);
        return lut;
    }

    /** Sets a manual RPM target. */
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

    // Still reads the battery so telemetry works; it no longer affects motor power
    private void updateBatteryVoltage() {
        if (voltageSensor != null && voltageTimer.seconds() > VOLTAGE_READ_PERIOD) {
            double measuredVoltage = voltageSensor.getVoltage();
            if (Double.isFinite(measuredVoltage) && measuredVoltage > 1.0) {
                voltage = measuredVoltage;
            }
            voltageTimer.reset();
        }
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

        // The right motor has the encoder. Read raw ticks so the robot config can't rescale it.
        DcMotorEx encoderMotor = motorRight != null ? motorRight : motorLeft;
        double velocityDegPerSec = encoderMotor.getVelocity() * 360.0 / TICKS_PER_REV;

        rawDegPerSec = velocityDegPerSec * VELOCITY_SCALE;
        double currentDegPerSec = Math.abs(rawDegPerSec);
        currentRpm = currentDegPerSec / DEG_PER_SEC_PER_RPM;

        if (!enabled) {
            power = 0;
            write(0);
            loopTimer.reset();
            return;
        }

        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        double calculatedRpm = DEFAULT_RPM;

        if (manualTargetRpm != null) {
            calculatedRpm = manualTargetRpm;
        } else if (providedSolution != null && providedSolution.isValid()) {
            calculatedRpm = providedSolution.rpm();
        } else {
            Pose pose = follower == null ? null : follower.pose();
            if (pose != null && Double.isFinite(pose.x()) && Double.isFinite(pose.y())) {
                double goalX = (goalSelector != null) ? goalSelector.x() : BioBuzzGoalSelector.RED_HIVE_X_INCHES;
                double goalY = (goalSelector != null) ? goalSelector.y() : BioBuzzGoalSelector.UPPER_CELL_Y_INCHES;

                BioBuzzFireControl.Solution solution = (fireControl != null) ? fireControl.calculate(
                        pose, dt, goalX, goalY, -1.43995, 0.0
                ) : null;

                if (solution != null && solution.isValid()) {
                    calculatedRpm = solution.rpm();
                } else {
                    double dist = Math.hypot(goalX - pose.x(), goalY - pose.y());
                    ShotLUT activeLut = (fireControl != null) ? fireControl.getShotCalculator().getShotLUT() : null;
                    ShotLUT lut = (activeLut != null && !activeLut.isEmpty()) ? activeLut : DEFAULT_SHOT_LUT;
                    calculatedRpm = lut.getRPM(dist);
                }
            }
        }

        updateBatteryVoltage();
        targetRpm = Range.clip(calculatedRpm, ABS_MIN_RPM, ABS_MAX_RPM);

        // The encoder closes the speed loop.
        double targetDegPerSec = targetRpm * DEG_PER_SEC_PER_RPM;
        double error = targetDegPerSec - currentDegPerSec;
        double ffPower = (targetRpm > 0) ? (kS + kV * targetDegPerSec) : 0.0;
        double feedbackPower = kP * error;
        // Floor power at 25% of feedforward when active to prevent negative error from cutting motor power completely and dropping RPM
        double nominalPower = (targetRpm > 0) ? Math.max(ffPower * 0.25, ffPower + feedbackPower) : 0.0;

        // Voltage compensation disabled. Original lines kept for reference:
        // double powerVoltage = Double.isFinite(voltage) && voltage > 1.0 ? voltage : REF_VOLTAGE;
        // double voltageScale = REF_VOLTAGE / powerVoltage;
        // double desiredPower = Range.clip(nominalPower * voltageScale, 0, 1);

        // Power is now used directly, with no battery scaling
        double desiredPower = Range.clip(nominalPower, 0, 1);

        // Slew-rate limit power to prevent violent instantaneous startup torque kicks or reverse jolts
        double maxPowerDelta = 4.0 * dt; // Ramps 0 to 1 over ~0.25 seconds
        power = Range.clip(desiredPower, power - maxPowerDelta, power + maxPowerDelta);
        power = Range.clip(power, 0, 1);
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
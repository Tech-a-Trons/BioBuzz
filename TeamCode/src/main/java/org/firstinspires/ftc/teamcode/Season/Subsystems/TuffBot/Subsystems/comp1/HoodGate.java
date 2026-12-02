package org.firstinspires.ftc.teamcode.Season.Subsystems.TuffBot.Subsystems.comp1;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import dev.nextftc.robot.Mechanism;

/** Hood + gate servos with velocity loss compensation. */
public class HoodGate implements Mechanism {
    private static final double GATE_OPEN   = 0;
    private static final double GATE_CLOSED = 0.25;

    private static final double HOOD_UP   = 0.45;   // dpad left
    private static final double HOOD_DOWN = 0.25;   // dpad down

    // ---- velocity compensation tuning ----
    // Works on the ratio of the RPM reading to itself, so it does not depend on the reading's units.
    private static final double HOOD_COMP_GAIN  = 4.438;   // servo units per 100% dip below the recent peak
    private static final double HOOD_COMP_MAX   = 0.1;     // max shift from the base position
    private static final double FAST_TAU        = 0.03;    // seconds, light smoothing of the RPM reading
    private static final double SLOW_TAU        = 0.6;     // seconds, how fast the baseline decays after a dip
    private static final double SPINUP_HOLD_SEC = 0.6;     // hold the base hood this long after the shooter starts
    private static final double MIN_READING     = 1.0;     // ignore readings below this (in the reading's own units)

    private static final double DEG_PER_SEC_PER_RPM = 6.0;
    private static final double VELOCITY_SCALE = 1.0;
    private static final double SPINNING_POWER_THRESHOLD = 0.01;

    private Servo hood, gate;
    private DcMotorEx flywheelMotor;
    private double hoodPos = Double.NaN, gatePos = Double.NaN;
    private double activeBaseHood = HOOD_UP;
    private double lastComp = 0.0;

    private final ElapsedTime compTimer = new ElapsedTime();
    private final ElapsedTime spinTimer = new ElapsedTime();
    private double fastRpm = 0, baselineRpm = 0;
    private boolean active = false;
    private boolean wasSpinning = false;

    // debug
    private double lastDipPct = 0, peakDipPct = 0;

    public void init(HardwareMap hardwareMap) {
        hood = hardwareMap.get(Servo.class, "hood");
        gate = hardwareMap.get(Servo.class, "gate");
        // Match FlywheelShooter: "outtakeleft" is the commanded motor and encoder source.
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "outtakeleft");
        compTimer.reset();
        spinTimer.reset();
    }

    @Override
    public void periodic() {
        Mechanism.super.periodic();
        if (flywheelMotor == null) return;

        double currentRpm = Math.abs(flywheelMotor.getVelocity(AngleUnit.DEGREES) * VELOCITY_SCALE)
                / DEG_PER_SEC_PER_RPM;
        boolean isSpinning = Math.abs(flywheelMotor.getPower()) > SPINNING_POWER_THRESHOLD;
        applyVelocityCompensation(isSpinning, 0, currentRpm);
    }

    private void setHood(double p) {
        double rounded = Math.round(p * 1000.0) / 1000.0;
        if (Double.isNaN(hoodPos) || Math.abs(rounded - hoodPos) >= 0.003) {
            hood.setPosition(rounded);
            hoodPos = rounded;
        }
    }

    private void setGate(double p) {
        double rounded = Math.round(p * 1000.0) / 1000.0;
        if (Double.isNaN(gatePos) || Math.abs(rounded - gatePos) >= 0.003) {
            gate.setPosition(rounded);
            gatePos = rounded;
        }
    }

    public Command presetUp()   { return instant(() -> { activeBaseHood = HOOD_UP; setHood(HOOD_UP); setGate(GATE_CLOSED); }); }
    public Command presetDown() { return instant(() -> { activeBaseHood = HOOD_DOWN; setGate(GATE_CLOSED); setHood(HOOD_DOWN); }); }
    public Command openGate()   { return instant(() -> setGate(GATE_OPEN)); }
    public Command closeGate()  { return instant(() -> setGate(GATE_CLOSED)); }

    /** Start-of-match positions: hood up, gate closed. */
    public void initPositions() {
        activeBaseHood = HOOD_UP;
        setHood(HOOD_UP);
        setGate(GATE_CLOSED);
    }

    /** Run each loop to adjust the hood when flywheel speed drops. */
    public void applyVelocityCompensation(boolean isSpinning, double targetRpm, double currentRpm) {
        if (hood == null) return;

        double dt = compTimer.seconds();
        compTimer.reset();
        dt = Math.min(Math.max(dt, 0.001), 0.1);

        if (!isSpinning || currentRpm <= 0) {
            active = false;
            wasSpinning = false;
            spinTimer.reset();
            peakDipPct = 0;
            lastDipPct = 0;
            lastComp = 0.0;
            setHood(activeBaseHood);
            return;
        }

        if (!wasSpinning) {
            // Start the hold exactly when FlywheelShooter first commands the motor on.
            spinTimer.reset();
            wasSpinning = true;
        }

        // Spin-up: follow the reading and hold the base position
        if (spinTimer.seconds() < SPINUP_HOLD_SEC || currentRpm < MIN_READING) {
            active = false;
            fastRpm = currentRpm;
            baselineRpm = (targetRpm > MIN_READING) ? targetRpm : currentRpm;
            lastDipPct = 0;
            lastComp = 0.0;
            setHood(activeBaseHood);
            return;
        }

        if (!active) {
            active = true;
            fastRpm = currentRpm;
            baselineRpm = (targetRpm > MIN_READING) ? targetRpm : currentRpm;
        }

        double aFast = 1.0 - Math.exp(-dt / FAST_TAU);
        double aSlow = 1.0 - Math.exp(-dt / SLOW_TAU);
        fastRpm += aFast * (currentRpm - fastRpm);

        double refRpm = (targetRpm > MIN_READING) ? Math.max(baselineRpm, targetRpm) : baselineRpm;

        if (fastRpm > refRpm) {
            // Track speed increases immediately so compensation is relative to the
            // flywheel's latest speed, including when the shooter target changes.
            baselineRpm = fastRpm;
        } else if (fastRpm >= baselineRpm * 0.98) {
            // Only lower the reference after the flywheel has recovered close to it.
            // This prevents a shot-induced dip from erasing its own compensation.
            baselineRpm += aSlow * (fastRpm - baselineRpm);
        }

        double effectiveBaseline = Math.max(baselineRpm, (targetRpm > MIN_READING ? targetRpm : 0));

        // How far the reading sits below its baseline, as a fraction of that baseline
        double dipPct = (effectiveBaseline - fastRpm) / Math.max(effectiveBaseline, MIN_READING);
        dipPct = Math.max(0.0, dipPct);
        lastDipPct = dipPct;
        peakDipPct = Math.max(peakDipPct, dipPct);

        double comp = Range.clip(dipPct * HOOD_COMP_GAIN, 0.0, HOOD_COMP_MAX);
        setHood(Range.clip(activeBaseHood + comp, 0.05, 0.95));
        lastComp = comp;
    }

    public double getHoodPosition() { return hoodPos; }
    public double getGatePosition() { return gatePos; }
    public double getLastCompensation() { return lastComp; }

    // debug getters ("reached speed" now means compensation is active)
    public boolean getReachedSpeed() { return active; }
    public double getDipPct()        { return lastDipPct; }
    public double getPeakDipPct()    { return peakDipPct; }
}
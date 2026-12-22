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
    private static final double GATE_OPEN   = 0.0;
    private static final double GATE_CLOSED = 0.25;

    private static final double HOOD_UP   = 0.29;   // dpad left / up
    private static final double HOOD_DOWN = 0.34;   // dpad down

    // ---- velocity compensation tuning ----
    // Works on the ratio of the RPM reading to itself, so it does not depend on the reading's units.
    private static final double HOOD_COMP_GAIN  = 2.0;    // servo adjustment gain per 100% dip below baseline
    private static final double HOOD_COMP_MAX   = 0.12;   // max shift from base position (keeps servo within physical linkage limits)
    private static final double FAST_TAU        = 0.03;   // seconds, light smoothing of the RPM reading
    private static final double SLOW_TAU        = 0.6;    // seconds, how fast the baseline decays after a dip
    private static final double SPINUP_HOLD_SEC = 0.8;    // hold the base hood this long during initial flywheel spin-up
    private static final double MIN_READING     = 1.0;    // ignore readings below this

    private static final double DEG_PER_SEC_PER_RPM = 6.0;
    private static final double VELOCITY_SCALE = 1.0;
    private static final double SPINNING_POWER_THRESHOLD = 0.01;

    private Servo hood, gate;
    private DcMotorEx flywheelMotor;
    private FlywheelShooter shooter;
    private double hoodPos = Double.NaN, gatePos = Double.NaN;
    private double activeBaseHood = HOOD_UP;
    private double lastComp = 0.0;
    private boolean fireControlHoodActive = false;

    private final ElapsedTime compTimer = new ElapsedTime();
    private final ElapsedTime spinTimer = new ElapsedTime();
    private double fastRpm = 0, baselineRpm = 0;
    private boolean active = false;
    private boolean wasSpinning = false;

    // debug
    private double lastDipPct = 0, peakDipPct = 0;

    public void init(HardwareMap hardwareMap) {
        init(hardwareMap, null);
    }

    public void init(HardwareMap hardwareMap, FlywheelShooter shooter) {
        this.shooter = shooter;
        hood = hardwareMap.get(Servo.class, "hood");
        gate = hardwareMap.get(Servo.class, "gate");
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
        boolean isSpinning = (shooter != null && shooter.isSpinning())
                || Math.abs(flywheelMotor.getPower()) > SPINNING_POWER_THRESHOLD
                || currentRpm > 10.0;
        double targetRpm = (shooter != null && shooter.isSpinning()) ? shooter.getTargetRpm() : 0;
        applyVelocityCompensation(isSpinning, targetRpm, currentRpm);
    }

    private void setHood(double p) {
        if (hood == null) return;
        double rounded = Range.clip(Math.round(p * 1000.0) / 1000.0, 0.0, 1.0);
        if (Double.isNaN(hoodPos) || Math.abs(rounded - hoodPos) >= 0.001) {
            hood.setPosition(rounded);
            hoodPos = rounded;
        }
    }

    private void setGate(double p) {
        if (gate == null) return;
        double rounded = Range.clip(Math.round(p * 1000.0) / 1000.0, 0.0, 1.0);
        if (Double.isNaN(gatePos) || Math.abs(rounded - gatePos) >= 0.001) {
            gate.setPosition(rounded);
            gatePos = rounded;
        }
    }

    public Command presetUp()   { return instant(() -> { fireControlHoodActive = false; activeBaseHood = HOOD_UP; setHood(HOOD_UP); setGate(GATE_CLOSED); }); }
    public Command presetDown() { return instant(() -> { fireControlHoodActive = false; activeBaseHood = HOOD_DOWN; setGate(GATE_CLOSED); setHood(HOOD_DOWN); }); }
    public Command openGate()   { return instant(() -> setGate(GATE_OPEN)); }
    public Command closeGate()  { return instant(() -> setGate(GATE_CLOSED)); }
    public Command toggleGate() { return instant(() -> setGate(Math.abs((Double.isNaN(gatePos) ? GATE_CLOSED : gatePos) - GATE_OPEN) < 0.05 ? GATE_CLOSED : GATE_OPEN)); }
    public Command adjustHood(double delta) {
        return instant(() -> {
            fireControlHoodActive = false;
            activeBaseHood = Range.clip(activeBaseHood + delta, HOOD_DOWN, HOOD_UP);
            setHood(activeBaseHood);
        });
    }

    /** Applies the fire-control hood setpoint directly and bypasses the legacy dip compensator. */
    public void setDynamicHoodPosition(double position) {
        if (!Double.isFinite(position)) return;
        fireControlHoodActive = true;
        activeBaseHood = Range.clip(position, 0.0, 0.40);
        lastComp = 0.0;
        setHood(activeBaseHood);
    }

    /** Start-of-match positions: hood up, gate closed. */
    public void initPositions() {
        fireControlHoodActive = false;
        activeBaseHood = HOOD_UP;
        setHood(HOOD_UP);
        setGate(GATE_CLOSED);
    }

    /** Run each loop to adjust the hood when flywheel speed drops. */
    public void applyVelocityCompensation(boolean isSpinning, double targetRpm, double currentRpm) {
        if (hood == null) return;
        if (fireControlHoodActive) {
            lastComp = 0.0;
            setHood(activeBaseHood);
            return;
        }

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
            spinTimer.reset();
            wasSpinning = true;
        }

        // Spin-up: hold base position while flywheel reaches speed
        if (spinTimer.seconds() < SPINUP_HOLD_SEC || currentRpm < MIN_READING) {
            active = false;
            fastRpm = currentRpm;
            baselineRpm = currentRpm;
            lastDipPct = 0;
            lastComp = 0.0;
            setHood(activeBaseHood);
            return;
        }

        if (!active) {
            active = true;
            fastRpm = currentRpm;
            baselineRpm = currentRpm;
        }

        double aFast = 1.0 - Math.exp(-dt / FAST_TAU);
        double aSlow = 1.0 - Math.exp(-dt / SLOW_TAU);
        fastRpm += aFast * (currentRpm - fastRpm);

        if (fastRpm > baselineRpm) {
            baselineRpm = fastRpm;
        } else if (fastRpm >= baselineRpm * 0.98) {
            baselineRpm += aSlow * (fastRpm - baselineRpm);
        }

        double effectiveBaseline = Math.max(baselineRpm, (targetRpm > MIN_READING ? targetRpm * 0.9 : MIN_READING));

        // How far the reading sits below its baseline, as a fraction of that baseline
        double dipPct = (effectiveBaseline - fastRpm) / Math.max(effectiveBaseline, MIN_READING);
        dipPct = Math.max(0.0, dipPct);
        lastDipPct = dipPct;
        peakDipPct = Math.max(peakDipPct, dipPct);

        double comp = Range.clip(dipPct * HOOD_COMP_GAIN, 0.0, HOOD_COMP_MAX);

        // Ensure target hood position stays strictly within physical mechanical limits [HOOD_DOWN, HOOD_UP] (0.25 to 0.45)
        double targetPos;
        if (activeBaseHood >= HOOD_UP) {
            targetPos = Range.clip(activeBaseHood - comp, HOOD_DOWN, HOOD_UP);
        } else {
            targetPos = Range.clip(activeBaseHood + comp, HOOD_DOWN, HOOD_UP);
        }
        setHood(targetPos);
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
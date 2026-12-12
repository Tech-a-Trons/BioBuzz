/*
 * BioBuzzTurret.java - EasyTurret tracker integrated with BioBuzz Fire Control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class BioBuzzTurret {
    private static final double MOTOR_CPR = 537.7;
    private static final double GEAR_RATIO = 3.0;
    private static final double TICKS_PER_DEG = MOTOR_CPR * GEAR_RATIO / 360.0;
    private static final double MIN_DEG = -180, MAX_DEG = 180;
    private static final double LIMIT_MARGIN_DEG = 5.0;
    private static final double UNWIND_ACCEL_DEG_S2 = 4000;

    private static final double TURRET_SIGN = 1;
    private static final double ZERO_OFFSET_DEG = 0;

    private static final double MAX_POWER = 0.8;
    private static final double MAX_VEL_DEG_S = 420;
    private static final double MAX_ACCEL_DEG_S2 = 6000;
    private static final double DECEL_DEG_S2 = 2500;
    private static final double LINEAR_ZONE_DEG = 4.0;

    private static final double kS = 0.04;
    private static final double kV = 0.0012;
    private static final double kVP = 0.001;
    private static final double kI = 0.0;
    private static final double I_ZONE_DEG = 3.0, MAX_INTEGRAL = 0.1;
    private static final double DEADBAND_DEG = 0.25;

    private static final double LATENCY_S = 0.07;
    private static final double OMEGA_ALPHA = 0.4;
    private static final double VEL_ALPHA = 0.4;
    private static final double TURRET_VEL_ALPHA = 0.5;

    private static final double ON_TARGET_DEG = 2.0;
    private static final double ON_TARGET_VEL_DEG_S = 40;
    private static final double KP_POS = Math.sqrt(DECEL_DEG_S2 / LINEAR_ZONE_DEG);

    private DcMotorEx turret;
    private Follower follower;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFireControl fireControl;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean haveLast = false;
    private double lastX, lastY, lastH;
    private double omega = 0, vx = 0, vy = 0;

    private double vCmd = 0, integral = 0, lastPower = 2;
    private double vMeas = 0;
    private double lastTargetDeg = Double.NaN;
    private boolean unwinding = false;

    private double desiredDeg, currentDeg, targetDeg, errorDeg, ffRate, power;
    private int ticks;

    public void init(HardwareMap hardwareMap, Follower follower, BioBuzzGoalSelector goalSelector) {
        this.follower = follower;
        this.goalSelector = goalSelector;
        this.fireControl = new BioBuzzFireControl();

        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0);
        timer.reset();
    }

    public void setFireControl(BioBuzzFireControl fireControl) {
        this.fireControl = fireControl;
    }

    public void update() {
        if (turret == null) return;

        double dt = timer.seconds();
        if (haveLast && dt < 0.002) return;
        timer.reset();

        Pose p = follower.pose();
        double x = p.x(), y = p.y(), h = p.heading();

        if (haveLast && dt < 0.1) {
            double dh = AngleUnit.normalizeRadians(h - lastH);
            omega = omega + OMEGA_ALPHA * (dh / dt - omega);
            vx = vx + VEL_ALPHA * ((x - lastX) / dt - vx);
            vy = vy + VEL_ALPHA * ((y - lastY) / dt - vy);
        }
        lastX = x; lastY = y; lastH = h;
        haveLast = true;

        double hp = h + omega * LATENCY_S;
        double xp = x + vx * LATENCY_S;
        double yp = y + vy * LATENCY_S;

        if (goalSelector != null) goalSelector.update(y);
        double gx = (goalSelector != null ? goalSelector.x() : 58.0) - xp;
        double gy = (goalSelector != null ? goalSelector.y() : 82.0) - yp;

        double targetFieldHeading = Math.atan2(gy, gx);

        BioBuzzFireControl.Solution solution = fireControl.calculate(
                new Pose(xp, yp, hp), dt, goalSelector != null ? goalSelector.x() : 58.0, goalSelector != null ? goalSelector.y() : 82.0, 8.0, 0.0
        );

        if (solution.isValid()) {
            targetFieldHeading = solution.fieldHeadingRadians();
        }

        double relDeg = Math.toDegrees(AngleUnit.normalizeRadians(targetFieldHeading - hp));
        desiredDeg = AngleUnit.normalizeDegrees(TURRET_SIGN * (relDeg - ZERO_OFFSET_DEG));

        double r2 = gx * gx + gy * gy;
        double bearingRate = (r2 > 1.0) ? (gy * vx - gx * vy) / r2 : 0;
        ffRate = TURRET_SIGN * Math.toDegrees(bearingRate - omega);

        ticks = turret.getCurrentPosition();
        currentDeg = ticks / TICKS_PER_DEG;
        vMeas = vMeas + TURRET_VEL_ALPHA * (turret.getVelocity() / TICKS_PER_DEG - vMeas);

        targetDeg = Double.NaN;
        double bestDist = Double.MAX_VALUE;
        for (int k = -2; k <= 2; k++) {
            double cand = desiredDeg + 360.0 * k;
            if (cand < MIN_DEG || cand > MAX_DEG) continue;
            double d = Math.abs(cand - currentDeg);
            if (d < bestDist) { bestDist = d; targetDeg = cand; }
        }
        if (Double.isNaN(targetDeg)) {
            targetDeg = Range.clip(desiredDeg, MIN_DEG, MAX_DEG);
            ffRate = 0;
        }

        if (!Double.isNaN(lastTargetDeg) && Math.abs(targetDeg - lastTargetDeg) > 180) unwinding = true;
        lastTargetDeg = targetDeg;

        if ((targetDeg >= MAX_DEG - 0.01 && ffRate > 0) || (targetDeg <= MIN_DEG + 0.01 && ffRate < 0)) ffRate = 0;

        errorDeg = targetDeg - currentDeg;
        double absErr = Math.abs(errorDeg);
        double vPos = (absErr <= LINEAR_ZONE_DEG)
                ? KP_POS * errorDeg
                : Math.copySign(Math.min(MAX_VEL_DEG_S,
                Math.sqrt(2.0 * DECEL_DEG_S2 * (absErr - LINEAR_ZONE_DEG / 2.0))), errorDeg);

        double vDes = Range.clip(ffRate + vPos, -MAX_VEL_DEG_S, MAX_VEL_DEG_S);
        if (unwinding && absErr < 15) unwinding = false;
        double maxStep = (unwinding ? UNWIND_ACCEL_DEG_S2 : MAX_ACCEL_DEG_S2) * Math.min(dt, 0.05);
        vCmd = Range.clip(vDes, vCmd - maxStep, vCmd + maxStep);

        double friction;
        if (Math.abs(vCmd) > 2.0) friction = Math.copySign(kS, vCmd);
        else if (absErr > DEADBAND_DEG) friction = Math.copySign(kS, errorDeg);
        else friction = 0;

        if (absErr < I_ZONE_DEG) {
            integral = Range.clip(integral + kI * errorDeg * Math.min(dt, 0.05), -MAX_INTEGRAL, MAX_INTEGRAL);
        } else {
            integral = 0;
        }

        power = friction + kV * vCmd + kVP * (vCmd - vMeas) + integral;
        power = Range.clip(power, -MAX_POWER, MAX_POWER);

        if (currentDeg > MAX_DEG + LIMIT_MARGIN_DEG && power > 0) power = 0;
        if (currentDeg < MIN_DEG - LIMIT_MARGIN_DEG && power < 0) power = 0;

        write(power);
    }

    private void write(double pw) {
        if (Math.abs(pw - lastPower) > 0.002 || (pw == 0 && lastPower != 0)) {
            turret.setPower(pw);
            lastPower = pw;
        }
    }

    public Command track() { return infinite(this::update); }

    public boolean isOnTarget() {
        return turret != null
                && Math.abs(errorDeg) <= ON_TARGET_DEG
                && Math.abs(vMeas - ffRate) <= ON_TARGET_VEL_DEG_S;
    }

    public double getDesiredDeg() { return desiredDeg; }
    public double getCurrentDeg() { return currentDeg; }
    public double getTargetDeg()  { return targetDeg; }
    public double getEncoderTicks() { return ticks; }
    public double getErrorDeg()                 { return errorDeg; }
    public double getFeedforwardDegPerSec()     { return ffRate; }
    public double getVelocityDegPerSec()        { return vMeas; }
    public double getRobotOmegaDegPerSec()      { return Math.toDegrees(omega); }
    public double getPower()                    { return power; }
    public boolean isUnwinding()                { return unwinding; }
}

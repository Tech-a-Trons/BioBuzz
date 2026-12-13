/*
 * BioBuzzTurret.java - Dual-Servo Turret tracker integrated with BioBuzz Fire Control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class BioBuzzTurret {
    // ---- Editable Gear / Servo Ratio (Default 2:1, editable anytime) ----
    public static double TURRET_RATIO = 2.0;

    private static final double MIN_DEG = -180, MAX_DEG = 180;
    private static final double TURRET_SIGN = 1;
    private static final double ZERO_OFFSET_DEG = 0;
    private static final double LATENCY_S = 0.07;
    private static final double OMEGA_ALPHA = 0.4;
    private static final double VEL_ALPHA = 0.4;

    private Servo turretServo1;
    private Servo turretServo2;
    private Follower follower;
    private BioBuzzGoalSelector goalSelector;
    private BioBuzzFireControl fireControl;
    private final ElapsedTime timer = new ElapsedTime();

    private boolean haveLast = false;
    private double lastX, lastY, lastH;
    private double omega = 0, vx = 0, vy = 0;

    private double desiredDeg = 0;
    private double currentDeg = 0;
    private double targetDeg = 0;

    public void init(HardwareMap hardwareMap, Follower follower, BioBuzzGoalSelector goalSelector) {
        this.follower = follower;
        this.goalSelector = goalSelector;
        this.fireControl = new BioBuzzFireControl();

        try {
            turretServo1 = hardwareMap.get(Servo.class, "turret1");
        } catch (Exception e) {
            turretServo1 = null;
        }

        try {
            turretServo2 = hardwareMap.get(Servo.class, "turret2");
        } catch (Exception e) {
            turretServo2 = null;
        }

        timer.reset();
    }

    public void setFireControl(BioBuzzFireControl fireControl) {
        this.fireControl = fireControl;
    }

    public static void setTurretRatio(double ratio) {
        TURRET_RATIO = ratio;
    }

    public void update() {
        if (turretServo1 == null && turretServo2 == null) return;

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
                new Pose(xp, yp, hp), dt, goalSelector != null ? goalSelector.x() : 58.0, goalSelector != null ? goalSelector.y() : 82.0, 0.0, 0.0
        );

        if (solution.isValid()) {
            targetFieldHeading = solution.fieldHeadingRadians();
        }

        double relDeg = Math.toDegrees(AngleUnit.normalizeRadians(targetFieldHeading - hp));
        desiredDeg = AngleUnit.normalizeDegrees(TURRET_SIGN * (relDeg - ZERO_OFFSET_DEG));
        targetDeg = Range.clip(desiredDeg, MIN_DEG, MAX_DEG);
        currentDeg = targetDeg;

        // Map target degrees [-180, 180] to servo positions factoring in the configurable ratio
        double normalizedPos = 0.5 + (targetDeg / 180.0) * 0.5 * (1.0 / TURRET_RATIO);
        double servo1Pos = Range.clip(normalizedPos, 0.0, 1.0);
        double servo2Pos = Range.clip(0.5 + (targetDeg / 180.0) * 0.5, 0.0, 1.0);

        if (turretServo1 != null) {
            turretServo1.setPosition(servo1Pos);
        }
        if (turretServo2 != null) {
            turretServo2.setPosition(servo2Pos);
        }
    }

    public double getCurrentDeg() { return currentDeg; }
    public double getDesiredDeg() { return desiredDeg; }
    public double getTargetDeg()  { return targetDeg; }
}

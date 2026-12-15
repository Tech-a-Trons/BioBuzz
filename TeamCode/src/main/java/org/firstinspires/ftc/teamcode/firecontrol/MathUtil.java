/*
 * MathUtil.java - Math utility functions for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/** Shared scalar interpolation, clamping, and angle-wrapping helpers for fire control. */
public final class MathUtil {
    private MathUtil() {}

    public static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }

    public static double interpolate(double start, double end, double t) {
        return start + (end - start) * t;
    }

    /**
     * Wraps an angle in radians to the range [-pi, pi).
     */
    public static double angleModulus(double angleRadians) {
        double twoPi = 2.0 * Math.PI;
        double angle = angleRadians % twoPi;
        if (angle >= Math.PI) {
            angle -= twoPi;
        } else if (angle < -Math.PI) {
            angle += twoPi;
        }
        return angle;
    }
}

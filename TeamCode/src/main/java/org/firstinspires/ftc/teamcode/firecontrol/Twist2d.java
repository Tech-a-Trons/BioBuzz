/*
 * Twist2d.java - 2D Twist for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/** Small planar motion: local-frame translation (dx, dy) and rotation (dtheta). */
public final class Twist2d {
    public double dx;
    public double dy;
    public double dtheta;

    public Twist2d() {
        this(0.0, 0.0, 0.0);
    }

    public Twist2d(double dx, double dy, double dtheta) {
        this.dx = dx;
        this.dy = dy;
        this.dtheta = dtheta;
    }
}

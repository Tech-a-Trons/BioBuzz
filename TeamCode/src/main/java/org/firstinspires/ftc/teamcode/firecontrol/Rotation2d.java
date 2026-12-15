/*
 * Rotation2d.java - 2D Rotation representation for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/** Immutable planar rotation stored as radians with cached sine and cosine values. */
public final class Rotation2d {
    private final double value;
    private final double cos;
    private final double sin;

    public Rotation2d() {
        this(0.0);
    }

    public Rotation2d(double radians) {
        this.value = radians;
        this.cos = Math.cos(radians);
        this.sin = Math.sin(radians);
    }

    /** Builds the direction of a vector; a near-zero vector defaults to zero rotation. */
    public Rotation2d(double x, double y) {
        double magnitude = Math.hypot(x, y);
        if (magnitude > 1e-6) {
            this.sin = y / magnitude;
            this.cos = x / magnitude;
        } else {
            this.sin = 0.0;
            this.cos = 1.0;
        }
        this.value = Math.atan2(this.sin, this.cos);
    }

    public static Rotation2d fromRadians(double radians) {
        return new Rotation2d(radians);
    }

    public static Rotation2d fromDegrees(double degrees) {
        return new Rotation2d(Math.toRadians(degrees));
    }

    public double getRadians() {
        return value;
    }

    public double getDegrees() {
        return Math.toDegrees(value);
    }

    public double cos() {
        return cos;
    }

    public double sin() {
        return sin;
    }

    public Rotation2d plus(Rotation2d other) {
        return rotateBy(other);
    }

    public Rotation2d minus(Rotation2d other) {
        return rotateBy(other.unaryMinus());
    }

    public Rotation2d unaryMinus() {
        return new Rotation2d(-value);
    }

    public Rotation2d rotateBy(Rotation2d other) {
        return new Rotation2d(
                cos * other.cos - sin * other.sin,
                cos * other.sin + sin * other.cos);
    }

    @Override
    public String toString() {
        return String.format("Rotation2d(Rads: %.2f, Deg: %.2f)", value, getDegrees());
    }
}

/*
 * Translation2d.java - 2D Translation/Vector for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/** Immutable two-dimensional vector used for field positions and offsets. */
public final class Translation2d {
    private final double x;
    private final double y;

    public Translation2d() {
        this(0.0, 0.0);
    }

    public Translation2d(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getNorm() {
        return Math.hypot(x, y);
    }

    public double getDistance(Translation2d other) {
        return Math.hypot(other.x - x, other.y - y);
    }

    public Translation2d rotateBy(Rotation2d other) {
        return new Translation2d(
                x * other.cos() - y * other.sin(),
                x * other.sin() + y * other.cos());
    }

    public Translation2d plus(Translation2d other) {
        return new Translation2d(x + other.x, y + other.y);
    }

    public Translation2d minus(Translation2d other) {
        return new Translation2d(x - other.x, y - other.y);
    }

    public Translation2d unaryMinus() {
        return new Translation2d(-x, -y);
    }

    public Translation2d times(double scalar) {
        return new Translation2d(x * scalar, y * scalar);
    }

    public Translation2d div(double scalar) {
        return new Translation2d(x / scalar, y / scalar);
    }

    @Override
    public String toString() {
        return String.format("Translation2d(X: %.2f, Y: %.2f)", x, y);
    }
}

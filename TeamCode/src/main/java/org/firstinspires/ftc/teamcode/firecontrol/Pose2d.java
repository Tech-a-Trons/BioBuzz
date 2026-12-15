/*
 * Pose2d.java - 2D Pose representation for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import com.pedropathing.math.Pose;

/**
 * Immutable planar position and orientation. Translation uses the project's field units
 * (inches in FTC paths), and rotation is stored in radians.
 */
public final class Pose2d {
    private final Translation2d translation;
    private final Rotation2d rotation;

    public Pose2d() {
        this(new Translation2d(), new Rotation2d());
    }

    public Pose2d(double x, double y, Rotation2d rotation) {
        this(new Translation2d(x, y), rotation);
    }

    public Pose2d(Translation2d translation, Rotation2d rotation) {
        this.translation = translation;
        this.rotation = rotation;
    }

    public Pose2d(Pose pedroPose) {
        this(pedroPose.x(), pedroPose.y(), new Rotation2d(pedroPose.heading()));
    }

    public double getX() {
        return translation.getX();
    }

    public double getY() {
        return translation.getY();
    }

    public Rotation2d getRotation() {
        return rotation;
    }

    public Translation2d getTranslation() {
        return translation;
    }

    public Pose toPedroPose() {
        return new Pose(getX(), getY(), rotation.getRadians());
    }

    public Pose2d exp(Twist2d twist) {
        double dx = twist.dx;
        double dy = twist.dy;
        double dtheta = twist.dtheta;

        // Use the small-angle limit near zero to avoid dividing by a tiny dtheta.
        double sinT = Math.sin(dtheta);
        double cosT = Math.cos(dtheta);

        double s, c;
        if (Math.abs(dtheta) < 1e-9) {
            s = 1.0 - 1.0 / 6.0 * dtheta * dtheta;
            c = 0.5 * dtheta;
        } else {
            s = sinT / dtheta;
            c = (1.0 - cosT) / dtheta;
        }

        Translation2d transform = new Translation2d(dx * s - dy * c, dx * c + dy * s);
        Translation2d newTranslation = translation.plus(transform.rotateBy(rotation));
        Rotation2d newRotation = rotation.plus(new Rotation2d(dtheta));

        return new Pose2d(newTranslation, newRotation);
    }

    public Pose2d plus(Pose2d other) {
        return new Pose2d(translation.plus(other.translation.rotateBy(rotation)), rotation.plus(other.rotation));
    }

    @Override
    public String toString() {
        return String.format("Pose2d(%s, %s)", translation, rotation);
    }
}

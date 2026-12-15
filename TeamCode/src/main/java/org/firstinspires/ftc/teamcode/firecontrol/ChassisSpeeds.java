/*
 * ChassisSpeeds.java - Kinematic velocities for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/**
 * Robot or field-relative chassis velocity. Linear velocity fields are meters/second;
 * angular velocity is radians/second. The conversion helpers rotate only the linear vector.
 */
public final class ChassisSpeeds {
    public double vxMetersPerSecond;
    public double vyMetersPerSecond;
    public double omegaRadiansPerSecond;

    public ChassisSpeeds() {
        this(0.0, 0.0, 0.0);
    }

    public ChassisSpeeds(double vxMetersPerSecond, double vyMetersPerSecond, double omegaRadiansPerSecond) {
        this.vxMetersPerSecond = vxMetersPerSecond;
        this.vyMetersPerSecond = vyMetersPerSecond;
        this.omegaRadiansPerSecond = omegaRadiansPerSecond;
    }

    public static ChassisSpeeds fromFieldRelativeSpeeds(
            double vxMetersPerSecond, double vyMetersPerSecond, double omegaRadiansPerSecond, Rotation2d robotAngle) {
        // Rotate the field vector by the inverse robot heading to express it in robot axes.
        double cos = robotAngle.cos();
        double sin = robotAngle.sin();
        double robotVx = vxMetersPerSecond * cos + vyMetersPerSecond * sin;
        double robotVy = -vxMetersPerSecond * sin + vyMetersPerSecond * cos;
        return new ChassisSpeeds(robotVx, robotVy, omegaRadiansPerSecond);
    }

    public static ChassisSpeeds fromRobotRelativeSpeeds(
            double vxMetersPerSecond, double vyMetersPerSecond, double omegaRadiansPerSecond, Rotation2d robotAngle) {
        double cos = robotAngle.cos();
        double sin = robotAngle.sin();
        double fieldVx = vxMetersPerSecond * cos - vyMetersPerSecond * sin;
        double fieldVy = vxMetersPerSecond * sin + vyMetersPerSecond * cos;
        return new ChassisSpeeds(fieldVx, fieldVy, omegaRadiansPerSecond);
    }
}

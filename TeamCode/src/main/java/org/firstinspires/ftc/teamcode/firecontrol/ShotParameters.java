/*
 * ShotParameters.java - Ballistic parameters for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.Objects;

/**
 * Shot parameters at a single distance: RPM, hood servo position, and time-of-flight (sec).
 * All three interpolate linearly so the LUT gives smooth values between data points.
 */
public final class ShotParameters {
    /** All zeros. Safe as a default when the LUT is empty. */
    public static final ShotParameters ZERO = new ShotParameters(0.0, 0.0, 0.0);

    private final double rpm;
    private final double hoodPosition;
    private final double tofSec;

    public ShotParameters(double rpm, double hoodPosition, double tofSec) {
        this.rpm = rpm;
        this.hoodPosition = hoodPosition;
        this.tofSec = tofSec;
    }

    public double rpm() {
        return rpm;
    }

    /** Legacy alias for the hood servo position. */
    public double angleDeg() {
        return hoodPosition;
    }

    public double tofSec() {
        return tofSec;
    }

    public double hoodPosition() {
        return hoodPosition;
    }

    public double timeOfFlightSeconds() {
        return tofSec;
    }

    public static ShotParameters interpolate(ShotParameters start, ShotParameters end, double t) {
        return new ShotParameters(
                MathUtil.interpolate(start.rpm, end.rpm, t),
                MathUtil.interpolate(start.hoodPosition, end.hoodPosition, t),
                MathUtil.interpolate(start.tofSec, end.tofSec, t));
    }

    public static InterpolatingTreeMap.Interpolator<ShotParameters> interpolator() {
        return ShotParameters::interpolate;
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (o == null || getClass() != o.getClass()) return false;
        ShotParameters that = (ShotParameters) o;
        return Double.compare(that.rpm, rpm) == 0 &&
                Double.compare(that.hoodPosition, hoodPosition) == 0 &&
                Double.compare(that.tofSec, tofSec) == 0;
    }

    @Override
    public int hashCode() {
        return Objects.hash(rpm, hoodPosition, tofSec);
    }

    @Override
    public String toString() {
        return String.format("ShotParameters(RPM: %.0f, Hood: %.3f, TOF: %.3f s)", rpm, hoodPosition, tofSec);
    }
}

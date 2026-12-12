/*
 * ShotParameters.java - Ballistic parameters for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.Objects;

/**
 * Ballistic parameters at a single distance: RPM, hood angle (deg), and time-of-flight (sec).
 * All three interpolate linearly so the LUT gives smooth values between data points.
 */
public final class ShotParameters {
    /** All zeros. Safe as a default when the LUT is empty. */
    public static final ShotParameters ZERO = new ShotParameters(0.0, 0.0, 0.0);

    private final double rpm;
    private final double angleDeg;
    private final double tofSec;

    public ShotParameters(double rpm, double angleDeg, double tofSec) {
        this.rpm = rpm;
        this.angleDeg = angleDeg;
        this.tofSec = tofSec;
    }

    public double rpm() {
        return rpm;
    }

    public double angleDeg() {
        return angleDeg;
    }

    public double tofSec() {
        return tofSec;
    }

    // FTC BioBuzz compatibility aliases
    public double hoodPosition() {
        return angleDeg;
    }

    public double timeOfFlightSeconds() {
        return tofSec;
    }

    public static ShotParameters interpolate(ShotParameters start, ShotParameters end, double t) {
        return new ShotParameters(
                MathUtil.interpolate(start.rpm, end.rpm, t),
                MathUtil.interpolate(start.angleDeg, end.angleDeg, t),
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
                Double.compare(that.angleDeg, angleDeg) == 0 &&
                Double.compare(that.tofSec, tofSec) == 0;
    }

    @Override
    public int hashCode() {
        return Objects.hash(rpm, angleDeg, tofSec);
    }

    @Override
    public String toString() {
        return String.format("ShotParameters(RPM: %.0f, Angle: %.1f deg, TOF: %.3f s)", rpm, angleDeg, tofSec);
    }
}

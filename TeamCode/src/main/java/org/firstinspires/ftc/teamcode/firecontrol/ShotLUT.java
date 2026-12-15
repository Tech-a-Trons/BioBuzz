/*
 * ShotLUT.java - Distance-keyed lookup table for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/**
 * Distance-keyed lookup table for RPM, hood position, and TOF. Wraps InterpolatingTreeMap
 * so all three stay in sync at any queried distance.
 *
 * Hood Servo Mapping:
 * - 0.0  = Hood ALL THE WAY UP (high arc, close shots)
 * - 0.35 = Hood ALL THE WAY DOWN (flat trajectory, long-distance shots)
 */
public final class ShotLUT {
    private final InterpolatingTreeMap<Double, ShotParameters> map;
    private int entryCount = 0;

    public ShotLUT() {
        map = new InterpolatingTreeMap<>(ShotParameters.interpolator());
    }

    /**
     * Creates a pre-calibrated ShotLUT for BioBuzz based on tuned empirical data:
     * - rpm = 2.66667 * distanceInches + 871.49
     * - hoodPosition: 0.0 (UP for close shots at 20") to 0.35 (DOWN for far shots at 120").
     */
    public static ShotLUT createBioBuzzDefaultTable() {
        ShotLUT lut = new ShotLUT();
        double slope = 2.66667; // Empirical RPM increase per additional inch of range
        double intercept = 871.49; // Base RPM term for the empirical distance fit

        double minDist = 20.0; // Near end of the calibrated hood mapping (inches)
        double maxDist = 120.0; // Far end of the calibrated hood mapping (inches)

        for (double distInches = 20.0; distInches <= 120.0; distInches += 5.0) {
            double rpm = Math.max(800.0, Math.min(1150.0, slope * distInches + intercept));

            // Map distance: 20" -> 0.0 (UP, high arc), 120" -> 0.35 (DOWN, straight shot)
            double frac = (distInches - minDist) / (maxDist - minDist);
            double hoodServoPos = MathUtil.clamp(frac * 0.35, 0.0, 0.35);

            double exitVelMps = ProjectileSimulator.rpmToExitVelocity(rpm, 0.1016, 0.6);
            double exitVelInSec = exitVelMps / 0.0254;
            double tof = distInches / Math.max(1.0, exitVelInSec * Math.cos(Math.toRadians(45.0)));
            lut.put(distInches, rpm, hoodServoPos, tof);
        }
        return lut;
    }

    /** Insert or overwrite the parameters at a given distance. */
    public void put(double distanceInches, ShotParameters params) {
        map.put(distanceInches, params);
        entryCount++;
    }

    /** Convenience: insert from individual fields. */
    public void put(double distanceInches, double rpm, double hoodPosition, double tofSec) {
        put(distanceInches, new ShotParameters(rpm, hoodPosition, tofSec));
    }

    /**
     * Get the interpolated parameters at a distance in inches. Returns ShotParameters.ZERO if empty.
     */
    public ShotParameters get(double distanceInches) {
        ShotParameters result = map.get(distanceInches);
        return result != null ? result : ShotParameters.ZERO;
    }

    public double getRPM(double distanceInches) {
        return get(distanceInches).rpm();
    }

    public double getHoodPosition(double distanceInches) {
        return get(distanceInches).hoodPosition();
    }

    public double getAngle(double distanceInches) {
        return get(distanceInches).angleDeg();
    }

    public double getTOF(double distanceInches) {
        return get(distanceInches).tofSec();
    }

    public void clear() {
        map.clear();
        entryCount = 0;
    }

    public int size() {
        return entryCount;
    }

    public boolean isEmpty() {
        return map.isEmpty();
    }
}

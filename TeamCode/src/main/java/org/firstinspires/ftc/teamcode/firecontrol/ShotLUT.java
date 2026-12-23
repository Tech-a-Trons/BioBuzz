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
 * Hood servo mapping uses the measured launch-angle endpoints:
 * - 95 degrees (top of travel) maps to servo 0.0
 * - 60 degrees (bottom of travel) maps to servo 0.40
 */
public final class ShotLUT {
    private static final double HOOD_TOP_ANGLE_DEG = 95.0;
    private static final double HOOD_BOTTOM_ANGLE_DEG = 60.0;
    private static final double HOOD_BOTTOM_SERVO_POSITION = 0.40;
    private static final double HOOD_SERVO_OFFSET = -0.065; // Shifted for snapped hood linkage

    private final InterpolatingTreeMap<Double, ShotParameters> map;
    private int entryCount = 0;

    public ShotLUT() {
        map = new InterpolatingTreeMap<>(ShotParameters.interpolator());
    }

    /**
     * Creates the default BioBuzz table from browser simulation CSV data.
     * Rows contain distance in inches, RPM, simulated launch angle in degrees, and simulator-derived
     * flight time. The CSV omits flight time, so each TOF was recalculated with its RPM/angle row.
     * Launch angle maps linearly from 95 degrees -> servo 0.0 to 60 degrees -> servo 0.40.
     */
    public static ShotLUT createBioBuzzDefaultTable() {
        double[][] simulatedRows = {
                {20, 2953.53, 79, 0.4963},
                {22, 2955.32, 78, 0.5008},
                {24, 2959.11, 77, 0.5048},
                {26, 2964.70, 76, 0.5082},
                {28, 2971.95, 75, 0.5112},
                {30, 3025.90, 75, 0.5502},
                {32, 3080.54, 75, 0.5856},
                {34, 3083.18, 74, 0.5826},
                {36, 3135.17, 74, 0.6133},
                {38, 3137.24, 73, 0.6088},
                {40, 3186.79, 73, 0.6361},
                {42, 3236.47, 73, 0.6621},
                {44, 3236.04, 72, 0.6552},
                {46, 3283.43, 72, 0.6789},
                {48, 3330.82, 72, 0.7016},
                {50, 3328.77, 71, 0.6932},
                {52, 3374.08, 71, 0.7141},
                {54, 3372.92, 70, 0.7055},
                {56, 3416.37, 70, 0.7250},
                {58, 3416.24, 69, 0.7161},
                {60, 3458.00, 69, 0.7343},
                {62, 3499.71, 69, 0.7520},
                {64, 3499.28, 68, 0.7423},
                {66, 3539.46, 68, 0.7590},
                {68, 3540.43, 67, 0.7492},
                {70, 3579.24, 67, 0.7650},
                {72, 3581.70, 66, 0.7551},
                {74, 3619.25, 66, 0.7701},
                {76, 3656.75, 66, 0.7847},
                {78, 3659.66, 65, 0.7743},
                {80, 3696.03, 65, 0.7882},
                {82, 3700.65, 64, 0.7779},
                {84, 3735.98, 64, 0.7912},
                {86, 3742.36, 63, 0.7808},
                {88, 3776.74, 63, 0.7935},
                {90, 3784.92, 62, 0.7831},
                {92, 3818.44, 62, 0.7952},
                {94, 3828.49, 61, 0.7848},
                {96, 3861.21, 61, 0.7964},
                {98, 3873.19, 60, 0.7860},
                {100, 3905.18, 60, 0.7971},
                {102, 3937.14, 60, 0.8081},
                {104, 3969.09, 60, 0.8189},
                {106, 4001.01, 60, 0.8296},
                {108, 4032.89, 60, 0.8401},
                {110, 4064.74, 60, 0.8505}
        };

        ShotLUT lut = new ShotLUT();
        for (double[] row : simulatedRows) {
            double distanceInches = row[0];
            double launchAngleDeg = row[2];
            double hoodServoPosition = hoodPositionForLaunchAngle(launchAngleDeg);
            lut.put(distanceInches, row[1], hoodServoPosition, row[3]);
        }
        return lut;
    }

    /** Converts the simulator's launch angle to the BioBuzz hood servo command. */
    public static double hoodPositionForLaunchAngle(double launchAngleDeg) {
        double angleRangeDeg = HOOD_TOP_ANGLE_DEG - HOOD_BOTTOM_ANGLE_DEG;
        double fraction = (HOOD_TOP_ANGLE_DEG - launchAngleDeg) / angleRangeDeg;
        return MathUtil.clamp(fraction * HOOD_BOTTOM_SERVO_POSITION + HOOD_SERVO_OFFSET,
                0.0, HOOD_BOTTOM_SERVO_POSITION);
    }

    /** Inverts the configured hood map so firing interlocks can reject over-steep shots. */
    public static double launchAngleForHoodPosition(double hoodPosition) {
        if (!Double.isFinite(hoodPosition)) return Double.NaN;
        double unshifted = hoodPosition - HOOD_SERVO_OFFSET;
        double fraction = MathUtil.clamp(unshifted / HOOD_BOTTOM_SERVO_POSITION, 0.0, 1.0);
        return HOOD_TOP_ANGLE_DEG - fraction * (HOOD_TOP_ANGLE_DEG - HOOD_BOTTOM_ANGLE_DEG);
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

    /** Legacy alias for the interpolated hood servo position. */
    public double getAngle(double distanceInches) {
        return getHoodPosition(distanceInches);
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

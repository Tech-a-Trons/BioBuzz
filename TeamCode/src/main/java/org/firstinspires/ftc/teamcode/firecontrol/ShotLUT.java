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
    private static final double HOOD_SERVO_OFFSET = 0.0; // Zero hood servo offset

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
                {20, 2810.21, 79, 0.5188},
                {22, 2811.91, 78, 0.5235},
                {24, 2815.52, 77, 0.5276},
                {26, 2820.84, 76, 0.5312},
                {28, 2875.49, 76, 0.5343},
                {30, 2879.07, 75, 0.5751},
                {32, 2931.05, 75, 0.6121},
                {34, 2933.57, 74, 0.6090},
                {36, 2983.04, 74, 0.6411},
                {38, 3032.72, 74, 0.6720},
                {40, 3032.15, 73, 0.6649},
                {42, 3079.42, 73, 0.6921},
                {44, 3126.72, 73, 0.7183},
                {46, 3124.10, 72, 0.7102},
                {48, 3169.19, 72, 0.7339},
                {50, 3214.24, 72, 0.7567},
                {52, 3210.36, 71, 0.7486},
                {54, 3253.42, 71, 0.7701},
                {56, 3250.59, 70, 0.7617},
                {58, 3291.87, 70, 0.7816},
                {60, 3333.07, 70, 0.8007},
                {62, 3329.88, 69, 0.7922},
                {64, 3369.49, 69, 0.8105},
                {66, 3367.71, 68, 0.8019},
                {68, 3405.87, 68, 0.8194},
                {70, 3443.97, 68, 0.8362},
                {72, 3442.42, 67, 0.8274},
                {74, 3479.22, 67, 0.8437},
                {76, 3479.30, 66, 0.8348},
                {78, 3514.92, 66, 0.8504},
                {80, 3550.48, 66, 0.8654},
                {82, 3551.22, 65, 0.8563},
                {84, 3585.72, 65, 0.8708},
                {86, 3588.26, 64, 0.8617},
                {88, 3621.78, 64, 0.8756},
                {90, 3626.14, 63, 0.8663},
                {92, 3658.78, 63, 0.8797},
                {94, 3665.01, 62, 0.8702},
                {96, 3696.83, 62, 0.8831},
                {98, 3704.95, 61, 0.8735},
                {100, 3736.03, 61, 0.8858},
                {102, 3746.09, 60, 0.8761},
                {104, 3776.49, 60, 0.8881},
                {106, 3806.86, 60, 0.8997},
                {108, 3837.20, 60, 0.9110},
                {110, 3867.50, 60, 0.9221}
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

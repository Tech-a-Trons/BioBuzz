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
                {20.00, 2953.54, 79.0, 0.4963},
                {21.00, 2949.53, 78.0, 0.5000},
                {22.00, 2955.31, 78.0, 0.5008},
                {23.00, 2928.81, 77.0, 0.5028},
                {24.00, 2959.11, 77.0, 0.5048},
                {25.00, 2936.38, 76.0, 0.5065},
                {26.00, 2964.70, 76.0, 0.5082},
                {27.00, 2993.31, 76.0, 0.5097},
                {28.00, 2971.95, 75.0, 0.5112},
                {29.00, 2998.82, 75.0, 0.5307},
                {30.00, 3025.90, 75.0, 0.5502},
                {31.00, 3053.16, 75.0, 0.5679},
                {32.00, 3080.54, 75.0, 0.5856},
                {33.00, 3057.33, 74.0, 0.5841},
                {34.00, 3083.18, 74.0, 0.5826},
                {35.00, 3109.14, 74.0, 0.5980},
                {36.00, 3135.17, 74.0, 0.6133},
                {37.00, 3161.26, 74.0, 0.6111},
                {38.00, 3137.25, 73.0, 0.6088},
                {39.00, 3161.99, 73.0, 0.6225},
                {40.00, 3186.80, 73.0, 0.6361},
                {41.00, 3211.63, 73.0, 0.6491},
                {42.00, 3236.47, 73.0, 0.6621},
                {43.00, 3261.33, 73.0, 0.6587},
                {44.00, 3236.04, 72.0, 0.6552},
                {45.00, 3259.73, 72.0, 0.6671},
                {46.00, 3283.43, 72.0, 0.6789},
                {47.00, 3307.13, 72.0, 0.6903},
                {48.00, 3330.82, 72.0, 0.7016},
                {49.00, 3306.10, 71.0, 0.6974},
                {50.00, 3328.77, 71.0, 0.6932},
                {51.00, 3351.43, 71.0, 0.7037},
                {52.00, 3374.09, 71.0, 0.7141},
                {53.00, 3351.19, 70.0, 0.7098},
                {54.00, 3372.92, 70.0, 0.7055},
                {55.00, 3394.65, 70.0, 0.7153},
                {56.00, 3416.37, 70.0, 0.7250},
                {57.00, 3438.07, 70.0, 0.7206},
                {58.00, 3416.25, 69.0, 0.7161},
                {59.00, 3437.13, 69.0, 0.7252},
                {60.00, 3458.00, 69.0, 0.7343},
                {61.00, 3478.86, 69.0, 0.7432},
                {62.00, 3499.71, 69.0, 0.7520},
                {63.00, 3479.17, 68.0, 0.7472},
                {64.00, 3499.28, 68.0, 0.7423},
                {65.00, 3519.37, 68.0, 0.7507},
                {66.00, 3539.46, 68.0, 0.7590},
                {67.00, 3559.53, 68.0, 0.7620},
                {68.00, 3540.43, 67.0, 0.7492},
                {69.00, 3559.85, 67.0, 0.7571},
                {70.00, 3579.24, 67.0, 0.7650},
                {71.00, 3598.62, 67.0, 0.7601},
                {72.00, 3581.70, 66.0, 0.7551},
                {73.00, 3600.48, 66.0, 0.7626},
                {74.00, 3619.25, 66.0, 0.7701},
                {75.00, 3638.01, 66.0, 0.7774},
                {76.00, 3656.75, 66.0, 0.7847},
                {77.00, 3641.46, 65.0, 0.7795},
                {78.00, 3659.66, 65.0, 0.7743},
                {79.00, 3677.85, 65.0, 0.7813},
                {80.00, 3696.02, 65.0, 0.7882},
                {81.00, 3682.97, 64.0, 0.7831},
                {82.00, 3700.65, 64.0, 0.7779},
                {83.00, 3718.32, 64.0, 0.7846},
                {84.00, 3735.98, 64.0, 0.7912},
                {85.00, 3725.15, 63.0, 0.7860},
                {86.00, 3742.35, 63.0, 0.7808},
                {87.00, 3759.55, 63.0, 0.7872},
                {88.00, 3776.74, 63.0, 0.7935},
                {89.00, 3768.16, 62.0, 0.7883},
                {90.00, 3784.92, 62.0, 0.7831},
                {91.00, 3801.69, 62.0, 0.7892},
                {92.00, 3818.44, 62.0, 0.7952},
                {93.00, 3812.12, 61.0, 0.7900},
                {94.00, 3828.49, 61.0, 0.7848},
                {95.00, 3844.85, 61.0, 0.7906},
                {96.00, 3861.21, 61.0, 0.7964},
                {97.00, 3857.19, 60.0, 0.7912},
                {98.00, 3873.18, 60.0, 0.7860},
                {99.00, 3889.19, 60.0, 0.7916},
                {100.00, 3905.18, 60.0, 0.7971},
                {101.00, 3921.16, 60.0, 0.8026},
                {102.00, 3937.15, 60.0, 0.8081},
                {103.00, 3953.12, 60.0, 0.8135},
                {104.00, 3969.09, 60.0, 0.8189},
                {105.00, 3985.05, 60.0, 0.8243},
                {106.00, 4001.00, 60.0, 0.8296},
                {107.00, 4016.96, 60.0, 0.8349},
                {108.00, 4032.89, 60.0, 0.8401},
                {109.00, 4048.82, 60.0, 0.8453},
                {110.00, 4064.74, 60.0, 0.8505}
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
    }

    public int size() {
        return map.size();
    }

    public boolean isEmpty() {
        return map.isEmpty();
    }
}

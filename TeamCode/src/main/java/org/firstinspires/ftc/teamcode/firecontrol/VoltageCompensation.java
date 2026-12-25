package org.firstinspires.ftc.teamcode.firecontrol;

/**
 * Scales the flywheel target RPM by battery voltage.
 * Data taken with BioBuzzSimpleTuner (displayed voltage, correction needed).
 * V3: each round of changes is stacked on the scale that was active during testing.
 * 10.86, 10.91 and 10.93 V disagreed, so they are averaged into one point at 10.90 V.
 * 10.13 V and 10.57 V disagreed (1.050 and 1.092), so both use their average.
 * Linear between points, held at the end values outside the measured range.
 */
public final class VoltageCompensation {
    // Voltages must stay in ascending order
    private static final double[] VOLTS = {10.13, 10.57, 10.77, 10.90, 11.05, 11.17, 11.30, 11.41, 11.55, 11.90};
    private static final double[] SCALE = {1.071, 1.071, 1.050, 1.012, 0.980, 0.980, 0.974, 0.951, 0.931, 0.911};

    private VoltageCompensation() {}

    /** Returns the multiplier to apply to the target RPM. */
    public static double rpmScale(double volts) {
        if (!Double.isFinite(volts) || volts <= 1.0) return 1.0; // bad reading: no correction
        if (volts <= VOLTS[0]) return SCALE[0];

        for (int i = 1; i < VOLTS.length; i++) {
            if (volts <= VOLTS[i]) {
                double t = (volts - VOLTS[i - 1]) / (VOLTS[i] - VOLTS[i - 1]);
                return SCALE[i - 1] + t * (SCALE[i] - SCALE[i - 1]);
            }
        }
        return SCALE[SCALE.length - 1];
    }
}
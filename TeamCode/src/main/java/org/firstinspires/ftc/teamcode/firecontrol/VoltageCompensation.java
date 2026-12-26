package org.firstinspires.ftc.teamcode.firecontrol;

/**
 * Scales the flywheel target RPM by battery voltage.
 * Straight-line fit to data taken with BioBuzzSimpleTuner (displayed voltage, correction needed).
 * The line is within 0.025 of every measured point.
 * The result is limited to the range of scales that were measured.
 */
public final class VoltageCompensation {
    private static final double MID_VOLTS = 11.075;  // average measured voltage
    private static final double MID_SCALE = 0.9931;  // average measured scale
    private static final double SLOPE = -0.1064;     // change in scale per volt
    private static final double MIN_SCALE = 0.911, MAX_SCALE = 1.071;

    private VoltageCompensation() {}

    /** Returns the multiplier to apply to the target RPM. */
    public static double rpmScale(double volts) {
        if (!Double.isFinite(volts) || volts <= 1.0) return 1.0; // bad reading: no correction
        double scale = MID_SCALE + SLOPE * (volts - MID_VOLTS);
        return Math.max(MIN_SCALE, Math.min(MAX_SCALE, scale));
    }
}
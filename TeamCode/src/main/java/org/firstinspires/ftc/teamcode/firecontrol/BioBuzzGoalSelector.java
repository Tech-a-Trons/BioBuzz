/*
 * BioBuzzGoalSelector.java - Goal selection for FTC BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/**
 * Picks which of the two same-alliance goals to aim at, using Pedro field coords (0..141.5).
 * Aims at the goal on the robot's side of the field; switches to the other goal after the
 * robot crosses the midline (with a small dead zone so it doesn't flicker on the line).
 */
public class BioBuzzGoalSelector {
    private static final double RED_X = 58.0, BLUE_X = 84.0; // Alliance goal X coordinates (inches)
    private static final double UPPER_Y = 82.0, LOWER_Y = 56.0; // Upper/lower goal Y coordinates (inches)

    private static final double MID_Y = 70.75; // Field midline used to choose the closer goal (inches)
    private static final double HYSTERESIS = 3.0; // Cross this far beyond midfield before switching goals (inches)

    private boolean red = true;
    private boolean upper = true;
    private boolean initialized = false;

    public void setAlliance(String alliance) {
        red = !"BLUE".equals(alliance);
        initialized = false;
    }

    /** Updates the active goal only after crossing the midline hysteresis band. */
    public void update(double robotY) {
        if (!initialized) {
            upper = robotY >= MID_Y;
            initialized = true;
        } else if (upper && robotY < MID_Y - HYSTERESIS) {
            upper = false;
        } else if (!upper && robotY > MID_Y + HYSTERESIS) {
            upper = true;
        }
    }

    public double x() { return red ? RED_X : BLUE_X; }
    public double y() { return upper ? UPPER_Y : LOWER_Y; }
    public boolean isUpper() { return upper; }
    public Translation2d getGoalPosition() { return new Translation2d(x(), y()); }
}

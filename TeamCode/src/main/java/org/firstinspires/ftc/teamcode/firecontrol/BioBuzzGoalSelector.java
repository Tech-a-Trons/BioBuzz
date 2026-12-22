/*
 * BioBuzzGoalSelector.java - Explicit upward-facing CELL selection for FTC BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/**
 * Stores the driver-selected upward-facing CELL and exposes its target position.
 *
 * <p>The two cell centers are modeled 18.8 inches apart around the 72-inch center of the
 * nominal 144-inch field. Alliance X coordinates use the averaged measured values that were
 * previously duplicated in BioBuzzFireControl. Confirm this coordinate transform against the
 * robot's Pedro localization and a physical field before match use.
 */
public class BioBuzzGoalSelector {
    public static final double RED_HIVE_X_INCHES = (57.65 + 57.26) / 2.0;
    public static final double BLUE_HIVE_X_INCHES = (83.53 + 83.62) / 2.0;

    public static final double FIELD_CENTER_Y_INCHES = 72.0;
    public static final double CELL_CENTER_SPACING_INCHES = 18.8;
    public static final double UPPER_CELL_Y_INCHES =
            FIELD_CENTER_Y_INCHES + CELL_CENTER_SPACING_INCHES / 2.0;
    public static final double LOWER_CELL_Y_INCHES =
            FIELD_CENTER_Y_INCHES - CELL_CENTER_SPACING_INCHES / 2.0;

    private boolean red = true;
    private boolean upperCellUp = true;
    private boolean cellStateConfirmed = false;

    public void setAlliance(String alliance) {
        red = !"BLUE".equals(alliance);
    }

    /** Sets which of the alliance's two cells is currently facing upward. */
    public void setUpperCellUp(boolean upperCellUp) {
        this.upperCellUp = upperCellUp;
        cellStateConfirmed = true;
    }

    /**
     * First press confirms the upper CELL is up; later presses toggle upper/lower.
     * Unknown field state blocks firing until the driver confirms it.
     */
    public void toggleUpperCellUp() {
        if (!cellStateConfirmed) {
            upperCellUp = true;
            cellStateConfirmed = true;
        } else {
            upperCellUp = !upperCellUp;
        }
    }

    public boolean isCellStateConfirmed() {
        return cellStateConfirmed;
    }

    public String selectedCellLabel() {
        return cellStateConfirmed ? (upperCellUp ? "upper CELL up" : "lower CELL up")
                : "not confirmed; press Y for upper, again for lower";
    }

    /** Returns whether the robot is on the field half containing the selected upward CELL. */
    public boolean isRobotOnSelectedCellSide(double robotYInches) {
        if (!cellStateConfirmed || !Double.isFinite(robotYInches)) return false;
        return upperCellUp
                ? robotYInches >= FIELD_CENTER_Y_INCHES
                : robotYInches < FIELD_CENTER_Y_INCHES;
    }

    /** Returns an empty string only when an active solution is safe to feed from this field side. */
    public String shotBlockReason(BioBuzzFireControl.Solution solution, double robotYInches) {
        if (!cellStateConfirmed) return "HIVE state not confirmed; press Y to select the upward CELL";
        if (solution == null || !solution.isValid()) return "no valid table shot";
        if (!isRobotOnSelectedCellSide(robotYInches)) return "robot is on the opposite side of the selected CELL";
        double launchAngle = ShotLUT.launchAngleForHoodPosition(solution.hoodPosition());
        if (!Double.isFinite(launchAngle) || launchAngle > 85.0) return "launch angle exceeds 85°";
        return "";
    }

    public boolean canFire(BioBuzzFireControl.Solution solution, double robotYInches) {
        return shotBlockReason(solution, robotYInches).isEmpty();
    }

    public double x() {
        return red ? RED_HIVE_X_INCHES : BLUE_HIVE_X_INCHES;
    }

    public double y() {
        return upperCellUp ? UPPER_CELL_Y_INCHES : LOWER_CELL_Y_INCHES;
    }

    public boolean isUpper() {
        return upperCellUp;
    }

    public boolean isRedAlliance() {
        return red;
    }

    public Translation2d getGoalPosition() {
        return new Translation2d(x(), y());
    }
}

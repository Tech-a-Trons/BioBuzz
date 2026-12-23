/*
 * BioBuzzGoalSelector.java - Explicit upward-facing CELL selection for FTC BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

/**
 * Stores the driver-selected or automatically inferred upward-facing CELL and exposes its target position.
 *
 * <p>The two cell centers are modeled 18.8 inches apart around the 72-inch center of the
 * nominal 144-inch field. Alliance X coordinates use the averaged measured values that were
 * previously duplicated in BioBuzzFireControl. Supports both automatic field-half inference and
 * manual override when desired.
 */
public class BioBuzzGoalSelector {
    public static final double RED_HIVE_X_INCHES = (57.65 + 57.26) / 2.0;
    public static final double BLUE_HIVE_X_INCHES = (83.53 + 83.62) / 2.0;

    public static final double FIELD_CENTER_Y_INCHES = 72.0;
    public static final double CELL_CENTER_SPACING_INCHES = 18.8; // 0.47752m cell spacing
    public static final double UPPER_CELL_Y_INCHES =
            FIELD_CENTER_Y_INCHES + CELL_CENTER_SPACING_INCHES / 2.0;
    public static final double LOWER_CELL_Y_INCHES =
            FIELD_CENTER_Y_INCHES - CELL_CENTER_SPACING_INCHES / 2.0;
    public static final double HYSTERESIS_INCHES = 3.0;

    // Authoritative HIVE geometry constants
    public static final double HIVE_TILT_DEG = 30.0; // 30° tilt
    public static final double HIVE_OPENING_WIDTH_M = 0.508; // 0.508m opening width
    public static final double HIVE_OPENING_LENGTH_M = 0.3556; // 0.3556m length
    public static final double HIVE_CELL_DEPTH_M = 0.3048; // 0.3048m depth
    public static final double HIVE_CENTER_HEIGHT_M = 1.51257; // 1.51257m center height
    public static final double HIVE_PIVOT_HEIGHT_M = 1.11633; // 1.11633m pivot height
    public static final double POLLEN_DIAMETER_M = 0.07112; // 0.07112m pollen diameter

    private boolean red = true;
    private boolean upperCellUp = true;
    private boolean initialized = false;
    private boolean manualOverride = false;

    public void setAlliance(String alliance) {
        red = !"BLUE".equals(alliance);
    }

    /** Automatically selects upper or lower cell based on which half of the field the robot is on (unless manual override is active). */
    public void update(double robotYInches) {
        if (!Double.isFinite(robotYInches) || manualOverride) return;
        if (!initialized) {
            upperCellUp = robotYInches >= FIELD_CENTER_Y_INCHES;
            initialized = true;
        } else if (upperCellUp && robotYInches < FIELD_CENTER_Y_INCHES - HYSTERESIS_INCHES) {
            upperCellUp = false;
        } else if (!upperCellUp && robotYInches > FIELD_CENTER_Y_INCHES + HYSTERESIS_INCHES) {
            upperCellUp = true;
        }
    }

    /** Manually sets upper or lower cell and enables manual override (preventing automatic field-half switching). */
    public void setUpperCellUp(boolean upperCellUp) {
        this.upperCellUp = upperCellUp;
        this.initialized = true;
        this.manualOverride = true;
    }

    /** Manually toggles upper or lower cell and enables manual override. */
    public void toggleUpperCellUp() {
        upperCellUp = !upperCellUp;
        this.initialized = true;
        this.manualOverride = true;
    }

    /** Clears manual override, returning goal selection to automatic field-half inference. */
    public void clearManualOverride() {
        manualOverride = false;
    }

    public boolean isManualOverride() {
        return manualOverride;
    }

    public boolean isCellStateConfirmed() {
        return true;
    }

    public String selectedCellLabel() {
        String mode = manualOverride ? "manual" : "automatic";
        return (upperCellUp ? "upper CELL" : "lower CELL") + " (" + mode + ")";
    }

    /** Returns whether the robot is on the field half containing the selected upward CELL. */
    public boolean isRobotOnSelectedCellSide(double robotYInches) {
        if (!Double.isFinite(robotYInches)) return true;
        return upperCellUp
                ? robotYInches >= FIELD_CENTER_Y_INCHES
                : robotYInches < FIELD_CENTER_Y_INCHES;
    }

    /** Returns an empty string only when an active solution is safe to feed from this field side. */
    public String shotBlockReason(BioBuzzFireControl.Solution solution, double robotYInches) {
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

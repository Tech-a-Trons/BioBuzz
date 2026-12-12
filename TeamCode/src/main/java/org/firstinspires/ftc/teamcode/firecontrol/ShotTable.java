/*
 * FTC-compatible distance lookup table adapted for BioBuzz from frc-fire-control.
 * Original project: https://github.com/eeveemara/frc-fire-control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE.
 * See LICENSE in this folder.
 */
package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.Map;
import java.util.TreeMap;

/**
 * Interpolates BioBuzz's measured shot settings by launcher-to-target distance.
 * Distance is in inches, matching this project's Pedro Pathing pose units.
 */
public final class ShotTable {
    private final TreeMap<Double, ShotParameters> entries = new TreeMap<>();

    public void put(double distanceInches, ShotParameters parameters) {
        if (!Double.isFinite(distanceInches) || distanceInches <= 0) {
            throw new IllegalArgumentException("distanceInches must be finite and positive");
        }
        if (parameters == null) throw new IllegalArgumentException("parameters cannot be null");
        entries.put(distanceInches, parameters);
    }

    /** Returns null when empty or outside the calibrated distance range; never extrapolates. */
    public ShotParameters get(double distanceInches) {
        if (entries.isEmpty() || !Double.isFinite(distanceInches)) return null;

        Map.Entry<Double, ShotParameters> low = entries.floorEntry(distanceInches);
        Map.Entry<Double, ShotParameters> high = entries.ceilingEntry(distanceInches);
        if (low == null || high == null) return null;
        if (low.getKey().doubleValue() == high.getKey().doubleValue()) return low.getValue();

        double fraction = (distanceInches - low.getKey()) / (high.getKey() - low.getKey());
        return ShotParameters.interpolate(low.getValue(), high.getValue(), fraction);
    }

    public boolean isEmpty() { return entries.isEmpty(); }
    public int size() { return entries.size(); }
    public void clear() { entries.clear(); }
}

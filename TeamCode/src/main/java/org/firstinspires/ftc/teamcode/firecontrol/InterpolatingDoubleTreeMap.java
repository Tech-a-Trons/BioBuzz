/*
 * InterpolatingDoubleTreeMap.java - Enhanced Interpolating Double Map for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.Map;
import java.util.TreeMap;

/**
 * Double-valued lookup table that linearly interpolates between neighboring keys.
 * Features zero-denominator safety, exact boundary handling, and robust midpoint validation.
 */
public final class InterpolatingDoubleTreeMap {
    private final TreeMap<Double, Double> map = new TreeMap<>();

    public void put(double key, double value) {
        if (Double.isFinite(key) && Double.isFinite(value)) {
            map.put(key, value);
        }
    }

    public Double get(double key) {
        if (map.isEmpty() || !Double.isFinite(key)) return null;
        Map.Entry<Double, Double> floor = map.floorEntry(key);
        Map.Entry<Double, Double> ceiling = map.ceilingEntry(key);

        if (floor == null && ceiling == null) return null;
        if (floor == null) return ceiling.getValue();
        if (ceiling == null) return floor.getValue();

        // Exact boundary handling
        if (floor.getKey().equals(ceiling.getKey()) || Math.abs(key - floor.getKey()) < 1e-9) {
            return floor.getValue();
        }
        if (Math.abs(key - ceiling.getKey()) < 1e-9) {
            return ceiling.getValue();
        }

        double span = ceiling.getKey() - floor.getKey();
        if (Math.abs(span) < 1e-9) {
            return floor.getValue();
        }

        // Robust midpoint validation / clamping fraction between 0.0 and 1.0
        double fraction = (key - floor.getKey()) / span;
        double clampedFraction = MathUtil.clamp(fraction, 0.0, 1.0);
        return floor.getValue() + clampedFraction * (ceiling.getValue() - floor.getValue());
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

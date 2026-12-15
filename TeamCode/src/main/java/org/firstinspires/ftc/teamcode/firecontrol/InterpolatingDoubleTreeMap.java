/*
 * InterpolatingDoubleTreeMap.java - Interpolating Double Map for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.Map;
import java.util.TreeMap;

/**
 * Double-valued lookup table that linearly interpolates between neighboring keys.
 * Queries outside the populated range use the nearest endpoint value.
 */
public final class InterpolatingDoubleTreeMap {
    private final TreeMap<Double, Double> map = new TreeMap<>();

    public void put(double key, double value) {
        map.put(key, value);
    }

    public Double get(double key) {
        if (map.isEmpty()) return null;
        Map.Entry<Double, Double> floor = map.floorEntry(key);
        Map.Entry<Double, Double> ceiling = map.ceilingEntry(key);

        if (floor == null && ceiling == null) return null;
        if (floor == null) return ceiling.getValue();
        if (ceiling == null) return floor.getValue();
        if (floor.getKey().equals(ceiling.getKey())) return floor.getValue();

        // The fraction is 0 at the lower key and 1 at the upper key.
        double fraction = (key - floor.getKey()) / (ceiling.getKey() - floor.getKey());
        return floor.getValue() + fraction * (ceiling.getValue() - floor.getValue());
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

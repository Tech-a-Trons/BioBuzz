/*
 * InterpolatingTreeMap.java - Enhanced Generic Interpolating Map for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.Map;
import java.util.TreeMap;

/**
 * Sorted numeric-key lookup table with caller-provided value interpolation.
 * Features zero-denominator safety, exact boundary handling, and robust midpoint validation.
 */
public final class InterpolatingTreeMap<K extends Number & Comparable<K>, V> {
    @FunctionalInterface
    public interface Interpolator<V> {
        V interpolate(V start, V end, double t);
    }

    private final TreeMap<K, V> map = new TreeMap<>();
    private final Interpolator<V> interpolator;

    public InterpolatingTreeMap(Interpolator<V> interpolator) {
        this.interpolator = interpolator;
    }

    public void put(K key, V value) {
        if (key != null && value != null) {
            map.put(key, value);
        }
    }

    public V get(K key) {
        if (map.isEmpty() || key == null) return null;
        Map.Entry<K, V> floor = map.floorEntry(key);
        Map.Entry<K, V> ceiling = map.ceilingEntry(key);

        if (floor == null && ceiling == null) return null;
        if (floor == null) return ceiling.getValue();
        if (ceiling == null) return floor.getValue();
        if (floor.getKey().compareTo(ceiling.getKey()) == 0) return floor.getValue();

        double floorK = floor.getKey().doubleValue();
        double ceilingK = ceiling.getKey().doubleValue();
        double keyD = key.doubleValue();

        // Exact boundary handling
        if (Math.abs(keyD - floorK) < 1e-9) return floor.getValue();
        if (Math.abs(keyD - ceilingK) < 1e-9) return ceiling.getValue();

        double span = ceilingK - floorK;
        if (Math.abs(span) < 1e-9) return floor.getValue();

        // Robust midpoint validation / clamping fraction between 0.0 and 1.0
        double fraction = (keyD - floorK) / span;
        double clampedFraction = MathUtil.clamp(fraction, 0.0, 1.0);
        return interpolator.interpolate(floor.getValue(), ceiling.getValue(), clampedFraction);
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

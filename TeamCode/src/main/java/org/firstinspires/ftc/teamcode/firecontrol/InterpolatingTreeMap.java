/*
 * InterpolatingTreeMap.java - Generic Interpolating Map for BioBuzz fire control
 *
 * MIT License, Copyright (c) 2026 FRC Team 5962 perSEVERE / FTC BioBuzz
 */

package org.firstinspires.ftc.teamcode.firecontrol;

import java.util.Map;
import java.util.TreeMap;

/**
 * Sorted numeric-key lookup table with caller-provided value interpolation.
 * Queries outside the key range use the nearest endpoint value.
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
        map.put(key, value);
    }

    public V get(K key) {
        if (map.isEmpty()) return null;
        Map.Entry<K, V> floor = map.floorEntry(key);
        Map.Entry<K, V> ceiling = map.ceilingEntry(key);

        if (floor == null && ceiling == null) return null;
        if (floor == null) return ceiling.getValue();
        if (ceiling == null) return floor.getValue();
        if (floor.getKey().compareTo(ceiling.getKey()) == 0) return floor.getValue();

        double floorK = floor.getKey().doubleValue();
        double ceilingK = ceiling.getKey().doubleValue();
        double keyD = key.doubleValue();

        // Let the value type choose how its own fields should be blended.
        double fraction = (keyD - floorK) / (ceilingK - floorK);
        return interpolator.interpolate(floor.getValue(), ceiling.getValue(), fraction);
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

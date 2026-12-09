// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.util.Range;

/**
 * An inverse interpolation function which determines where within an interpolation range an object
 * lies. This behavior can be linear or nonlinear.
 *
 * @param <T> The type that the {@link InverseInterpolator} will operate on.
 */
@FunctionalInterface
public interface InverseInterpolator<T> {
    /**
     * Return where within interpolation range [0, 1] q is between startValue and endValue.
     *
     * @param startValue Lower part of interpolation range.
     * @param endValue Upper part of interpolation range.
     * @param q Query.
     * @return Interpolant in range [0, 1].
     */
    double inverseInterpolate(T startValue, T endValue, T q);

    /**
     * Returns inverse interpolator for Double.
     *
     * @return Inverse interpolator for Double.
     */
    static InverseInterpolator<Double> forDouble() {
        return InverseInterpolator::inverseLerp;
    }

    static double inverseLerp(double a, double b, double q) {
        // q = a + (b − a)t
        // (b − a)t = q − a
        // t = (q − a)/(b − a)
        if (Math.abs(a - b) < 1e-9) {
            return 0.0;
        } else {
            return Range.clip((q - a) / (b - a), 0, 1);
        }
    }

}
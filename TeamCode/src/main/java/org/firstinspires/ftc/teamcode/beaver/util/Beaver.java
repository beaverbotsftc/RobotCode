package org.firstinspires.ftc.teamcode.beaver.util;

import java.util.Arrays;

public class Beaver {
    public static double EPSILON = 1e-6;

    public static <T> T[] concat(T[] first, T[] second) {
        T[] result = Arrays.copyOf(first, first.length + second.length);
        System.arraycopy(
                second, 0,
                result, first.length,
                second.length
        );
        return result;
    }

    public static <T> T[] prepend(T element, T[] array) {
        T[] result = Arrays.copyOf(array, array.length + 1);
        System.arraycopy(array, 0, result, 1, array.length);
        result[0] = element;
        return result;
    }

    public static <T> T[] append(T element, T[] array) {
        T[] result = Arrays.copyOf(array, array.length + 1);
        result[array.length] = element;
        return result;
    }

    public static double modulus(double x, double mod) {
        return x - Math.floor(x / mod) * mod;
    }

    public static double safeDiv(double x, double y) {
        return x * y / (y * y + EPSILON);
    }

    public static double safeDiv(double x, double y, double epsilon) {
        return x * y / (y * y + epsilon);
    }

    public static double smoothAbs(double x) { return Math.sqrt(x * x + EPSILON); }
    public static double smoothAbs(double x, double epsilon) { return Math.sqrt(x * x + epsilon); }

    public static double nonzero(double x) { return Math.copySign(smoothAbs(x), x); };
    public static double nonzero(double x, double epsilon) { return Math.copySign(smoothAbs(x, epsilon), x); };

    public static double signumZero(double x) {
        return Math.copySign(1, x);
    }

    public static boolean isPositive(double x) {
        return signumZero(x) == 1;
    }

    public static boolean isNegative(double x) {
        return !isPositive(x);
    }

    public static boolean isApproxZero(double x) {
        return Math.abs(x) < EPSILON;
    }

    // Both p and q must be positive
    public static int divCeil(int p, int q) {
        return (p + q - 1) / q;
    }
}

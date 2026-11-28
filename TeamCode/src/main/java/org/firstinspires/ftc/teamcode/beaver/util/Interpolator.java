package org.firstinspires.ftc.teamcode.beaver.util;

public class Interpolator {
    double[][] x;
    double[] y;

    public Interpolator(double[][] x, double[] y) {
        this.x = x;
        this.y = y;
    }

    /*
    public double evaluate(double[] x) {
        // TODO
        // Extrapolate linearly if needed
    }

    // Assumes monotonicity along the plane
    public double invert(double y, double[] x, int plane) {
        // TODO
        // Plane means what axis is free
        // x means starting from where
    }

    // Assumes monotonicity
    public double invert(double y) {
        if (x[0].length != 1) throw new IllegalArgumentException("This method overload must only be used on 1D spaces.");
        // x[0] is fine because, in 1D, all points will be on the plane, so just pick one.
        return invert(y, x[0], 0);
    }
     */
}

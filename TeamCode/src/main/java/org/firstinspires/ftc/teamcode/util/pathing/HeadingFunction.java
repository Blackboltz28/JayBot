package org.firstinspires.ftc.teamcode.util.pathing;

import org.firstinspires.ftc.teamcode.util.pathing.types.Bezier;

import java.util.function.Function;

public class HeadingFunction {

    private final double t_step;
    private final double[] heading;

    public HeadingFunction(double resolution) {
        this.t_step = resolution;
        this.heading = new double[(int) (1.0 / resolution + 1)];
    }

    private int getIndex(double t) {
        return (int) Math.round(t / t_step);
    }

    public double get(double t) {
        return heading[getIndex(t)];
    }

    public void setConstant(double value) {
        for (double t = 0; t < 1; t += t_step) {
            heading[getIndex(t)] = value;
        }
    }

    public void setLinear(double start, double end) {
        for (double t = 0; t < 1; t += t_step) {
            heading[getIndex(t)] = t * (end-start) + start;
        }
    }

    public void setTangential(Bezier bezier) {
        for (double t = 0; t < 1; t += t_step) {
            heading[getIndex(t)] = bezier.calculateDirection(t);
        }
    }

    public void setCustom(Function<Double, Double> supplier) {
        for (double t = 0; t < 1; t += t_step) {
            heading[getIndex(t)] = supplier.apply(t);
        }
    }

    private void setCustom(double[] custom) {
        for (double t = 0; t < 1; t += t_step) {
            int index = getIndex(t);
            heading[index] = custom[index];
        }
    }
}

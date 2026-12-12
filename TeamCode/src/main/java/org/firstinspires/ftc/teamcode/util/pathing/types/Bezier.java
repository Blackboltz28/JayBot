package org.firstinspires.ftc.teamcode.util.pathing.types;

import org.firstinspires.ftc.teamcode.util.pathing.HeadingFunction;
import org.firstinspires.ftc.teamcode.util.types.Point;

import java.util.ArrayList;
import java.util.Arrays;


public class Bezier {
    private ArrayList<Point> points = new ArrayList<>();
    private final int n;
    private final double t_step;
    private Point[] bezier;
    private Point[] derivative;
    private double[] radii;
    private double[] distance;
    public double length;

    public Bezier(double resolution, Point... points) {
        t_step = resolution;

        bezier = new Point[(int) (1.0 / t_step + 1)];
        derivative = new Point[(int) (1.0 / t_step + 1)];
        radii = new double[(int) (1.0 / t_step + 1)];
        distance = new double[(int) (1.0 / t_step + 1)];

        this.points.addAll(Arrays.asList(points));
        n = points.length;
    }

    private double factorial(int n) {
        long result = 1;
        for (int i = 2; i <= n; i++) {
            result *= i;
        }
        return result;
    }

    private double binomial_coefficient(int n, int k) {
        return factorial(n) / (factorial(k) * factorial (n - k));
    }

    private int getIndex(double t) {
        return (int) Math.round(t / t_step);
    }

    public Point get(double t) {
        return bezier[getIndex(t)];
    }

    public double dist_to_t(double dist) {
        if (dist <= 0) return 0.0;
        if (dist >= length) return 1.0;

        for (double t = 0.0; t < 1.0; t += t_step) {
            int i = getIndex(t), iNext = getIndex(t + t_step);
            if (dist >= distance[i] && dist < distance[iNext]) {
                double frac = (dist - distance[i]) / (distance[iNext] - distance[i]);
                return t + frac * t_step;
            }
        }

        return 1.0;
    }

    /**
     * Gets the distance from start to the point at value t
     * @param t t value
     * @return distance from start
     */
    public double getDistance(double t) {
        return distance[getIndex(t)];
    }

    /**
     * returns the estimated distance along the bezier from the start
     * Used for updating estimated trajectory distance
     * @param p robot position
     * @return estimated distance
     */
    public double getDistance(Point p) {
        int bestIndex = 0;
        double minDist = p.distance(bezier[0]);
        for (int i = 1; i < bezier.length; i++) {
            double d = p.distance(bezier[i]);
            if (d < minDist) { minDist = d; bestIndex = i; }
        }
        return distance[bestIndex];
    }

    public Point calculatePoint(double t) {
        Point point = new Point();

        for (int i = 0; i < n; i++) {
            double factor = binomial_coefficient(n, i) * Math.pow(1-t,n-i) * Math.pow(t, i);

            point.x += factor * points.get(i).x;
            point.y += factor * points.get(i).y;
        }

        return point;
    }

    public double calculateDirection(double t) {
        Point p1 = calculatePoint(t);
        Point p2 = calculatePoint(t + t_step);
        return Math.atan2(p2.y - p1.y, p2.x - p1.x);
    }

    public Point calculateDerivative(double t) {
        if (n < 2) {
            return new Point(0.0, 0.0);
        }

        Point derivative = new Point();

        for (int i = 0; i < n-1; i++) {
            double factor = n * binomial_coefficient(n-1, i) * Math.pow(1-t, n-1-i) * Math.pow(t, i);

            derivative.x += factor * (points.get(i+1).x - points.get(i).x);
            derivative.y += factor * (points.get(i+1).y - points.get(i).y);
        }

        return derivative;
    }

    public Point calculateConcavity(double t) {
        if (n < 3) {
            return new Point(0.0, 0.0);
        }

        Point concavity = new Point();

        for (int i = 0; i < n-2; i++) {
            double factor = (n-1) * n * binomial_coefficient(n-2, i) * Math.pow(1-t, n-2-i) * Math.pow(t, i);

            concavity.x += factor * (points.get(i+2).x - 2*points.get(i+1).x + points.get(i).x);
            concavity.y += factor * (points.get(i+2).y - 2*points.get(i+1).y + points.get(i).y);
        }

        return concavity;
    }

    public double calculateRadius(double t) {
        int index = (int) Math.round(t / t_step);

        Point deriv = derivative[index];
        Point concavity = calculateConcavity(t);

        double dy_dx = deriv.y / deriv.x;
        double d2y_dx2 = ((deriv.x * concavity.y) - (deriv.y * concavity.x)) / Math.pow(deriv.x, 3);

        return Math.pow(1 + (dy_dx * dy_dx), 3.0/2.0) / Math.abs(d2y_dx2);
    }

    public double getLength() {
        return length;
    }

    public double getResolution() {
        return t_step;
    }

    /**
     * Builds the lookup arrays for the Bézier curve
     * @implNote computationally expensive
     */
    public void build() {
        double dist = 0.0;

        for (double t = 0; t <= 1; t += t_step) {

            bezier[getIndex(t)] = calculatePoint(t);

            Point deriv = calculateDerivative(t);
            derivative[getIndex(t)] = deriv;

            double radius = calculateRadius(t);
            radii[getIndex(t)] = radius;

            dist += Math.sqrt((deriv.x * deriv.x) + (deriv.y * deriv.y)) * t_step;
            distance[getIndex(t)] = dist;
        }
    }
}

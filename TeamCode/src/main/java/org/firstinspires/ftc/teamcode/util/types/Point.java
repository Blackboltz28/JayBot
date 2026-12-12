package org.firstinspires.ftc.teamcode.util.types;

import androidx.annotation.NonNull;

public class Point {
    public double x, y;

    public Point(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public Point(int[] p) {
        this.x = p[0];
        this.y = p[1];
    }

    public Point(Point newPoint) {
        this.x = newPoint.x;
        this.y = newPoint.y;
    }

    public Point(Pose pose) {
        this.x = pose.x;
        this.y = pose.y;
    }

    public Point() {
        this.x = 0;
        this.y = 0;
    }

    public double direction() {
        return Math.atan2(y, x);
    }

    public Point augment(Point aug) {
        return new Point(x + aug.x, y + aug.y);
    }

    public Point augment(double x_, double y_) {
        return new Point(x + x_, y + y_);
    }

    public boolean equals(Point p) {
        return p.x == x && p.y == y;
    }

    public double distance(Point p) {
        return Math.sqrt((x-p.x)*(x-p.x) + (y-p.y)*(y-p.y));
    }

    public boolean withinRange(Point p, double range) {
        return (p.x >= x - range && p.x <= x + range) && (p.y >= y - range && p.y <= y + range);
    }

    @NonNull
    @Override
    public String toString() {
        return "X: " + x + ", Y: " + y;
    }
}
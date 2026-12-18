package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.InterpolatingTreeMap;
import org.firstinspires.ftc.teamcode.util.InverseInterpolator;

import java.util.Arrays;
import java.util.TreeSet;

public class MathTools {
    // Tools for calculating distance and our needed shooting velocities

    private static final InterpolatingTreeMap<Double, ShooterParams> SHOOTER_MAP = new InterpolatingTreeMap<>(
            InverseInterpolator.forDouble(),
            ShooterParams::interpolate
    );

    static {
        SHOOTER_MAP.put(38.23, new ShooterParams(1270, 0));
        SHOOTER_MAP.put(44.8369, new ShooterParams(1280, 0));
        SHOOTER_MAP.put(48.5789, new ShooterParams(1310, 0));
        SHOOTER_MAP.put(52.808, new ShooterParams(1340, 0));
        SHOOTER_MAP.put(60.9319, new ShooterParams(1360, 0));
        SHOOTER_MAP.put(68.50, new ShooterParams(1400, 0));
        SHOOTER_MAP.put(78.168, new ShooterParams(1480, 0));
    }

    public static double getInterpolatedTPS(double distance) {
        return SHOOTER_MAP.get(distance).TPS;
    }

    public static double calculateDistance(Pose p1, Pose p2) {
        // Return Euclidean distance between two points
        return Math.sqrt(Math.pow(p1.x() - p2.x(), 2) + Math.pow(p1.y() - p2.y(), 2));
    }

    public static double calculateNeededTPS(double distance) {
        // This is just a quart function we found with a regression model
        return (
                    (-0.0088293) * Math.pow(distance, 3) +
                    (1.52604) * Math.pow(distance, 2) +
                    (-82.21307) * distance + 2685.0636
        );
    }

    public static class InterpLUT {
        private TreeSet<Point> points;

        public InterpLUT(TreeSet<Point> points) {
            this.points = points;
        }

        public void addPoint(Point p) {
            points.add(p);
        }

        public double interpolate(double value) {
            if (points.size() < 2) {
                return -1;
            }

            Point startP = points.lower(new Point(0, value));
            Point endP = points.higher(new Point(0, value));

            return startP.distance + (value - startP.value) * ((endP.distance - startP.distance)/(endP.value - startP.value));

        }

        public static class Point implements Comparable<Point> {
            public double distance;
            public double value;

            public Point(double distance, double value) {
                this.distance = distance;
                this.value = value;
            }

            @Override
            public int compareTo(Point other) {
                return Double.compare(this.value, other.value);
            }
        }
    }

    public static class ShooterParams {
        public double TPS;
        public double ToF;

        public ShooterParams(double TPS, double ToF) {
            this.TPS = TPS;
            this.ToF = ToF;
        }

        public ShooterParams interpolate(ShooterParams endValue, double t) {
            double interpTPS = this.TPS + (endValue.TPS - this.TPS) * t;
            double interpToF = this.ToF + (endValue.ToF - this.ToF) * t;
            return new ShooterParams(interpTPS, interpToF);
        }
    }
}

package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.math.Pose;

import java.util.Arrays;
import java.util.TreeSet;

public class MathTools {
    // Tools for calculating distance and our needed shooting velocities
    private static final double LAUNCH_ANGLE = Math.toRadians(65.0); // IN RADIANS
    private static final double GOAL_HEIGHT = 59.55; // INCHES
    private static final double LAUNCH_HEIGHT = 7.0; // INCHES
    private static final double GRAVITY = 386.0886; // LITTLE G IN INCHES PER SECOND^2

    public static double calculateNeededVelocity(double distance) {
        return (distance / Math.cos(LAUNCH_ANGLE))
                * Math.sqrt(GRAVITY /
                (2 * (distance * Math.tan(LAUNCH_ANGLE) - (GOAL_HEIGHT - LAUNCH_HEIGHT))));
    }

    public static double calculateDistance(Pose p1, Pose p2) {
        // Return Euclidean distance between two points
        return Math.sqrt(Math.pow(p1.x() - p2.x(), 2) + Math.pow(p1.y() - p2.y(), 2));
    }

    public static double calculateNeededTPS(double distance) {
        // This is just a quart function we found with a regression model
        return (
                (7.269819343 * Math.pow(10, -5)) * Math.pow(distance, 4) +
                        (-0.0216330485) * Math.pow(distance, 3) +
                        (2.337016932) * Math.pow(distance, 2) +
                        (-104.6395725) * distance + 2949.474477
        );
    }
    public static InterpLUT populateInterpLUT() {
        InterpLUT interpTable = new InterpLUT(
            new TreeSet<>(
                Arrays.asList(
                    // our points would go here
                )
            )
        );
        return interpTable;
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
}

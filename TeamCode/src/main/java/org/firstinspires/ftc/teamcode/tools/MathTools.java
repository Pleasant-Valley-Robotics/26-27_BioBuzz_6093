package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.utils.InterpolatingTreeMap;
import org.firstinspires.ftc.teamcode.utils.InverseInterpolator;
import org.firstinspires.ftc.teamcode.utils.Interpolator;

public class MathTools {
    // Tools for calculating distance and our needed shooting velocities
    private static final InterpolatingTreeMap<Double, ShooterParams> SHOOTER_MAP = new InterpolatingTreeMap<>(
            InverseInterpolator.forDouble(),
            ShooterParams::interpolate
    );

    static {
        // Populate shooter map here (TpS stays 0 for now)
        SHOOTER_MAP.put(52.3, new ShooterParams(1160, 0));
        SHOOTER_MAP.put(77.56, new ShooterParams(1200, 0));
        SHOOTER_MAP.put(92.76, new ShooterParams(1240, 0));
        SHOOTER_MAP.put(63.0, new ShooterParams(1160, 0));
        /*
        SHOOTER_MAP.put(53, new ShooterParams(1180, 0));
        SHOOTER_MAP.put(83.97571122033175, new ShooterParams(1300, 0));
        SHOOTER_MAP.put(91.5, new ShooterParams(1320, 0));
        SHOOTER_MAP.put(, new ShooterParams(, ));
        SHOOTER_MAP.put(, new ShooterParams(, ));
        SHOOTER_MAP.put(, new ShooterParams(, ));
        SHOOTER_MAP.put(, new ShooterParams(, ));

         */

    }

    public static double getInterpolatedTPS(double distance) {
        return SHOOTER_MAP.get(distance).TPS;
    }

    public static Pose findSOTFTarget(Follower follower, double latency) {

        Pose robotPose = follower.pose();
        Velocity robotVelocity = follower.velocity();
        Pose goalPose = DriveTools.chooseTarget(robotPose);
        Pose futurePose = robotPose.plus(robotVelocity.toVector2D().toPose().times(latency));

        // If we need to we can run a loop here that recalculates tof a couple of times
        double initialDist = calculateDistance(futurePose, goalPose);
        double tof = SHOOTER_MAP.get(initialDist).ToF;

        Pose velocityOffset = robotVelocity.toVector2D().toPose().times(tof);
        // end loop
        return goalPose.minus(velocityOffset);
    }

    // Finds heading from p1 to p2
    public static double findHeading(Pose p1, Pose p2) {
        double xDif = p2.x() - p1.x();
        double yDif = p2.y() - p1.y();

        // Use tan-1 to get raw target heading before normalizing
        double rawTargetHeading = Math.atan2(yDif, xDif);
        // Normalize radians within -2(pi), 2(pi)
        return AngleUnit.normalizeRadians(rawTargetHeading);
    }


    public static double calculateDistance(Pose p1, Pose p2) {
        // Return Euclidean distance between two points
        return Math.sqrt(Math.pow(p1.x() - p2.x(), 2) + Math.pow(p1.y() - p2.y(), 2));
    }

    public static double calculateNeededTPS(double distance) {
        // This is just a quart function we found with a regression model
        return (0);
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
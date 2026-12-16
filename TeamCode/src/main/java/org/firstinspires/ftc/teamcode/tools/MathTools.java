package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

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
        SHOOTER_MAP.put(0.0, new ShooterParams(0, 0));
    }

    public static Pose findSOTFTarget(Follower follower, double latency) {

        Pose robotPose = follower.pose();
        Velocity robotVelocity = follower.velocity();
        Pose goalPose = DriveTools.chooseTarget(robotPose);
        Pose futurePose = robotPose.plus(robotVelocity.toVector2D().toPose().times(latency));

        // If we need to we can run a loop here until 34 that recalculates tof a couple of times
        double initialDist = calculateDistance(futurePose, goalPose);
        double tof = SHOOTER_MAP.get(initialDist).ToF;

        Pose velocityOffset = robotVelocity.toVector2D().toPose().times(tof);

        return goalPose.minus(velocityOffset);
    }


    public static double calculateDistance(Pose p1, Pose p2) {
        // Return Euclidean distance between two points
        return Math.sqrt(Math.pow(p1.x() - p2.x(), 2) + Math.pow(p1.y() - p2.y(), 2));
    }

    public static double calculateNeededTPS(double distance) {
        // This is just a quart function we found with a regression model
        return (0);
    }

    public static double interpolateNeededTPS(double distance) {
        return SHOOTER_MAP.get(distance).TPS;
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

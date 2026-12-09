package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

public class MathTools {
    // Tools for calculating distance and our needed shooting velocities

    public static Pose findSOTFTarget(Follower follower, double latency) {
        Pose robotPose = follower.pose();
        Velocity robotVelocity = follower.velocity();
        Pose goalPose = DriveTools.chooseTarget(follower);

        Pose futurePose = robotPose.plus(robotVelocity.toVector2D().toPose().times(latency));

        Pose adjustedGoal = goalPose.minus(futurePose);
        double distance = calculateDistance()


    }
    public static double calculateDistance(Pose p1, Pose p2) {
        // Return Euclidean distance between two points
        return Math.sqrt(Math.pow(p1.x() - p2.x(), 2) + Math.pow(p1.y() - p2.y(), 2));
    }

    public static double calculateNeededTPS(double distance) {
        // This is just a quart function we found with a regression model
        return (0);
    }
}

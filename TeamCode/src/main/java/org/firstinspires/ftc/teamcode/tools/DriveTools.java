package org.firstinspires.ftc.teamcode.tools;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

@Config
public class DriveTools {
    // Mostly tools for auto locking

    // Corners (Left and right is according to the visualizer):
    // Far Left: 77.61, 57.48
    // Far Right:  90.42, 57.48
    // Close Left: 77.61, 83.26
    // Close Right: 90.42, 83.26

    public static double autoLockingXLeft = 50.83;
    public static double autoLockingXRight = 64.48;
    public static double autoLockingYFar = 83.26;
    public static double autoLockingYClose = 57.49;
    public static Pose autoLockingTarget;
    public static double kPLimelight = .05;
    public static double kPOdometry = 1.0;

    public static boolean isFar(Pose p) {
        return p.y() > 70.75;
    }

    public static Pose chooseTarget (Pose p) {
        if (p.y() > 70.75) {
            if (p.x() > 57.5) {
                autoLockingTarget = new Pose(autoLockingXLeft, autoLockingYFar);
            } else {
                autoLockingTarget = new Pose(autoLockingXRight, autoLockingYFar);
            }
        } else {
            if (p.x() > 57.5) {
                autoLockingTarget = new Pose(autoLockingXLeft, autoLockingYClose);
            } else {
                autoLockingTarget = new Pose(autoLockingXRight, autoLockingYClose);
            }
        }
        return autoLockingTarget; // Return the target for telemetry
    }
    public static double findAutoLockingAngle(Pose p) {
        // Uses trig to find the angle we need to aim at
        // We have an x and a y, we can use tangent to find our target heading

        double xDif = autoLockingTarget.x() - p.x();
        double yDif = autoLockingTarget.y() - p.y();

        // Use tan-1 to get raw target heading before normalizing
        double rawTargetHeading = Math.atan2(yDif, xDif);
        // Normalize radians within -2(pi), 2(pi)
        // This shouldn't really be necessary as we normalize again later, but it doesn't hurt anything
        rawTargetHeading = AngleUnit.normalizeRadians(rawTargetHeading);
        return AngleUnit.normalizeRadians(rawTargetHeading);
    }

    public static double autoLockChassis(double currentHeading, double targetHeading) {
        double error = targetHeading - currentHeading;

        error = AngleUnit.normalizeRadians(error);
        double turnPower = kPOdometry * error;

        return Range.clip(turnPower, -1.0, 1.0);
    }

    // Unused as of now, but copied from last year
    public static void driveFieldRelative(Follower follower, double forward, double right, double rotate) {
        // First, convert direction being asked to drive to polar coordinates
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);



        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta -
                follower.pose().heading());

        // Third, convert back to cartesian
        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        follower.manual(newForward, -newRight, rotate); // CHANGE THIS BACK TO DRIVE OR HOLD
    }
}

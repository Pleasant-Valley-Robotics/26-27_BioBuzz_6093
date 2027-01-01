package org.firstinspires.ftc.teamcode.tools;

import com.pedropathing.math.Pose;

public class PoseLibrary {
    // Reset positions:
    public static final Pose gardenCorner = new Pose(7.80559, 7.08315, Math.toRadians(180)); // Assuming you go intake forward
    public static final Pose farCorner = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
    public static final Pose farHiveCorner = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME this is the top left corner of the hive structure (same as what pioneers uses)

    // Auto Positions - Starts
    public static final Pose closeStart = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
    public static final Pose farStart = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME

    // Intake Positions
    public static final Pose farFlowerStart = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
    public static final Pose farFlowerEnd = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
    public static final Pose sideFlowerStart = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
    public static final Pose sideFlowerEnd = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME

    // Control points
    //      I actually have no clue how many of these we need
    public static final Pose fromCloseToParkControl = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
    public static final Pose fromFarToParkControl = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME

    // Parks
    public static final Pose farPark = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
    public static final Pose closePark = new Pose(0, 0, Math.toRadians(0)); //TODO: FIND ME
}

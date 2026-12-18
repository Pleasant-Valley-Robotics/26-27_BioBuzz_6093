package org.firstinspires.ftc.teamcode.subsystems;

//import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;

//@Configurable
public class Vision2 {
    private final Limelight3A limelight;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    public Vision2(HardwareMap h) {
        limelight = h.get(Limelight3A.class, "limelight");
        initAprilTag();

        limelight.pipelineSwitch(1);
        limelight.start(); // Start looking
    }

    public double findErrorForAutoLocking(int color, boolean far) { // Far should be true if we are targeting the far hive
        List<AprilTagDetection> detections = aprilTag.getDetections();

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

            }
        }

        // I don't feel like doing this right now
        return 0.0;
    }

    private boolean checkForValidAprilTag(int aprilTagID, int color, boolean far) {
        return false;
    }

    private void initAprilTag() {
        aprilTag = new AprilTagProcessor.Builder().build();

        VisionPortal.Builder builder = new VisionPortal.Builder();

        builder.setCamera(BuiltinCameraDirection.BACK);

        builder.addProcessor(aprilTag);
        visionPortal = builder.build();
    }
}

package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, mecanumConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig mecanumConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FLDrive");
        c.frontRightName.set("FRDrive");
        c.backLeftName.set("BLDrive");
        c.backRightName.set("BRDrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static HDriveConfig hDriveConfig = new HDriveConfig( c -> {
        c.motorName.set("HDriveMotor");
        c.motorDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.705269220307118);
        c.yPodOffset.set(7.267455453947774);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.28737006052367087);
                Controller secondaryTranslationalForward = Controller.proportional(0.1061755586940591);
                Controller primaryTranslationalLateral = Controller.proportional(0.4126068198497754);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1524471948772142);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.011643755599757591));
                c.brake.set(Controller.proportionalFeedforward(0.009897192259793953));

                c.headingFeedback.set(Controller.proportional(4.308513405457922));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.057222569146104525, 0.00680436894278055));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11640794694041247, 0.028025167703702267));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013501302094353616, -1.623562182495773E-4));

                c.maxAchievableForwardVelocity.set(84.91191149424372);
                c.maxAchievableStrafeVelocity.set(69.71723031710678);
                c.naturalForwardDeceleration.set(26.06126212051372);
                c.naturalStrafeDeceleration.set(62.25008448465393);
            }
    );

}
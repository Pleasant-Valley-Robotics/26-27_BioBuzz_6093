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
        c.xPodOffset.set(-5.335194745401698);
        c.yPodOffset.set(-5.5264858936700305);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.28887585891635464);
                Controller secondaryTranslationalForward = Controller.proportional(0.10673191096448167);
                Controller primaryTranslationalLateral = Controller.proportional(0.3472451377560256);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12829779983988493);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01126593540209993));
                c.brake.set(Controller.proportionalFeedforward(0.009576045091784939));

                c.headingFeedback.set(Controller.proportional(4.281888976919151));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06429536374747978, 0.005812783788049119));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1575606478423129, 0.10215483598967423));
                c.quadraticBrakeCoefficients.set(Matrix.diag(8.318135763512849E-4, 0.0015073797872109972));

                c.maxAchievableForwardVelocity.set(86.1973079980334);
                c.maxAchievableStrafeVelocity.set(71.1578786786351);
                c.naturalForwardDeceleration.set(36.418662332920455);
                c.naturalStrafeDeceleration.set(49.454637507953215);
            }
    );

}
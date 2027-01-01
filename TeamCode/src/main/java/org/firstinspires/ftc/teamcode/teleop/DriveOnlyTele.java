package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.tools.Storage;

@TeleOp(name="Drive Only Teleop")
public class DriveOnlyTele extends OpMode {
    Follower follower;
    Turret turret;
    Transfer transfer;
    Intake intake;

    double downPose = .08;
    double upPose = .11;
    boolean transferUp = false;

    boolean outOfBounds = false;
    double direction = 0;

    public void init() {
        follower =Constants.create(hardwareMap);
        turret = new Turret(hardwareMap);
        transfer = new Transfer(hardwareMap);
        intake = new Intake(hardwareMap);
    }

    public void loop() {
        follower.update();
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        double intakePower = gamepad2.left_stick_y;

        ManualDrive.driveOrHold(follower, forward, strafe, rotate);

        double turretPower = turret.findAutoAimPower(Math.toDegrees(follower.pose().heading()), 0);
        //turret.setServoPowers(gamepad2.left_stick_x);
        //turret.setServoPowers(.15);
        turret.setServoPowers(turretPower);

        if (gamepad2.aWasPressed()) {
            transfer.openTransfer();
        }
        if (gamepad2.bWasPressed()) {
            transfer.closeTransfer();
        }

        telemetry.addData("TurretPower", turretPower);
        telemetry.addData("Robot heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Turret analog", turret.getAnalogPosition());
        telemetry.addData("Turret encoder", turret.getQuadPosition());
    }

    @Override
    public void stop() {
        Storage.turretStartHeading = turret.getQuadPosition();
    }
}

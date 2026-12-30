package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name="Drive Only Teleop")
public class DriveOnlyTele extends OpMode {
    Follower follower;
    Turret turret;
    Transfer transfer;
    Intake intake;

    double downPose = .08;
    double upPose = .11;
    boolean transferUp = false;

    public void init() {
        follower =Constants.create(hardwareMap);
        turret = new Turret(hardwareMap, false);
        transfer = new Transfer(hardwareMap);
        intake = new Intake(hardwareMap);
    }

    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        double intakePower = gamepad2.left_stick_y;

        ManualDrive.driveOrHold(follower, forward, strafe, rotate);

        double turretPower = gamepad2.left_stick_x;
        turret.setServoPowers(turretPower);

        if (gamepad2.aWasPressed()) {
            transfer.openTransfer();
        }
        if (gamepad2.bWasPressed()) {
            transfer.closeTransfer();
        }

        telemetry.addData("Turret Power", turretPower);
        telemetry.addData("Turret analog", turret.getAnalogPosition());
        telemetry.addData("Turret encoder", turret.getQuadPosition());



    }
}

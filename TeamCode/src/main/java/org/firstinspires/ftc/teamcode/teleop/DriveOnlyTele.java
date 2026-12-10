package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
@TeleOp(name="Drive Only Teleop")
public class DriveOnlyTele extends OpMode {
    Mecanum drivetrain;

    public void init() {
        drivetrain = new Mecanum(hardwareMap, Constants.mecanumConfig);
    }

    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        drivetrain.drive(new DrivePowers(forward, strafe, rotate), true);
    }
}

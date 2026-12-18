package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name="Drive Only Teleop")
public class DriveOnlyTele extends OpMode {
    Mecanum drivetrain;
    Turret turret;

    public void init() {
        drivetrain = new Mecanum(hardwareMap, Constants.mecanumConfig);
        turret = new Turret(hardwareMap, false);
    }

    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        drivetrain.drive(new DrivePowers(forward, strafe, rotate), true);


        double turretPower = gamepad2.left_stick_y;
        turret.setServoPower(turretPower);

        telemetry.addData("Turret Power", turretPower);
        telemetry.addData("Turret analog", turret.getAnalogPosition());
        telemetry.addData("Turret encoder", turret.getQuadPosition());



    }
}

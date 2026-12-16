package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
@TeleOp(name="Drive Only Teleop")
public class DriveOnlyTele extends OpMode {
    Mecanum drivetrain;
    CRServo s1;
    CRServo s2;

    public void init() {
        drivetrain = new Mecanum(hardwareMap, Constants.mecanumConfig);
        s1 = hardwareMap.get(CRServo.class, "turretServo1");
        s2 = hardwareMap.get(CRServo.class, "turretServo2");
    }

    public void loop() {
        double forward = -gamepad1.left_stick_y;

        s1.setPower(forward);
        s2.setPower(forward);

        telemetry.addData("Forward", forward);
        telemetry.update();
    }
}

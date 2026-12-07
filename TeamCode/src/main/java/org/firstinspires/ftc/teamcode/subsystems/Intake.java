package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;


public class Intake {
    private final DcMotorEx intakeMotor;
    private final Servo intakeServo;

    // TUNABLE VARIABLES
    private final double DOWN_POSE = 0.3;
    private final double UP_POSE = 0.6;

    public Intake(HardwareMap h) {
        intakeMotor = h.get(DcMotorEx.class, "intakeMotor");
        intakeServo = h.get(Servo.class, "intakeServo");

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeServo.setDirection(Servo.Direction.FORWARD);

        // Make sure we set our motor directions
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);


        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double power) {
        intakeMotor.setPower(power);
    }

    public void flowerIntakeUp() {
        intakeServo.setPosition(UP_POSE);
    }

    public void flowerIntakeDown() {
        intakeServo.setPosition(DOWN_POSE);
    }

    public double getServoPose() {
        return intakeServo.getPortNumber();
    }

    public double getPower() {
        return intakeMotor.getPower();
    }


}

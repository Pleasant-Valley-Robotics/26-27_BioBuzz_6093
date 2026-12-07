package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Transfer {
    private final DcMotorEx motor;
    private final Servo servo;

    // TUNABLE VARIABLES HERE!

    public static final double OPEN_SERVO_POSE = 0.0;
    public static final double CLOSE_SERVO_POSE = 0.5;


    public Transfer(HardwareMap h) {
        motor = h.get(DcMotorEx.class, "transferMotor");
        servo = h.get(Servo.class, "transferServo");

        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        servo.setDirection(Servo.Direction.FORWARD);

        closeTransfer();
    }

    public void setPower(double p) {
        motor.setPower(p);
    }

    public void openTransfer() {
        servo.setPosition(OPEN_SERVO_POSE);
    }

    public void closeTransfer() {
        servo.setPosition(CLOSE_SERVO_POSE);
    }

    public double getServoPose() {
        return servo.getPosition();
    }


}

package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.CachedServo;
@Configurable
public class Transfer {
    private final CachedMotor motor;
    private final CachedServo servo;

    // TUNABLE VARIABLES HERE!

    public static final double OPEN_SERVO_POSE = 0.0;
    public static final double CLOSE_SERVO_POSE = 0.5;


    public Transfer(HardwareMap h) {
        motor = new CachedMotor(h.get(DcMotorEx.class, "transferMotor"), 0.001);
        servo = new CachedServo(h.get(Servo.class, "transferServo"), 0.001);

        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        servo.setDirection(Servo.Direction.FORWARD);

        closeTransfer();
    }

    public void setPower(double p) {
        motor.setPower(p);
    }

    public double getPower() {
        return motor.raw().getPower();
    }



    public void openTransfer() {
        servo.setPosition(OPEN_SERVO_POSE);
    }

    public void closeTransfer() {
        servo.setPosition(CLOSE_SERVO_POSE);
    }

    public double getServoPose() {
        return servo.raw().getPosition();
    }


}

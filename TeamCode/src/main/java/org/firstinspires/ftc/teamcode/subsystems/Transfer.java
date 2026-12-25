package org.firstinspires.ftc.teamcode.subsystems;

//import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.CachedServo;
//@Configurable
public class Transfer {
    private final CachedServo servo;

    // TUNABLE VARIABLES HERE!

    public static final double OPEN_SERVO_POSE = 0.08;
    public static final double CLOSE_SERVO_POSE = 0.11;


    public Transfer(HardwareMap h) {
        servo = new CachedServo(h.get(Servo.class, "transferServo"), 0.001);

        servo.setDirection(Servo.Direction.FORWARD);

        closeTransfer();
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

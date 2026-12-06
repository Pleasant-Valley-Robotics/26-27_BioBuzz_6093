package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Turret {

    private final DcMotorEx motor;
    private final CRServo servo;

    private int lastSpeed = 0;


    // TUNABLE VARIABLES
    // Remove these later!! (or maybe don't idk)
    public static double motorKp = 90.0;
    public static double motorKi = 0.13;
    public static double motorKd = 0.5;
    public static double motorKf = 10.75;

    public static double servoKp = 0.5;
    public static double servoKi = 0.0;
    public static double servoKd = 0.0;

    public static double servoKpLL = 0.0367;
    public static double servoKiLL = 0.0;
    public static double servoKdLL = 0.0;


    public Turret(HardwareMap h) {
        motor = h.get(DcMotorEx.class, "turretMotor");
        servo = h.get(CRServo.class, "turretServo");


        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        servo.setDirection(DcMotorSimple.Direction.FORWARD);

        motor.setVelocityPIDFCoefficients(motorKp, motorKi, motorKd, motorKf);
    }

    public void setTurretSpeed(int speed) {
        lastSpeed = speed;
        motor.setVelocity(speed);
    }

    public double autoAimAngle() {
        // I don't know how this thing is actually supposed to be controlled
        // Right now I assume we're using a servo
        // But I don't know if we use it on continuous rotation mode or position mode
        return 0.0;
    }

    public double autoAimPower(Pose rp, Pose tp, double visionError) { // Robot pose, target pose
        if (visionError != -9999) {
            double turnPower = servoKpLL * visionError;

            return Math.max(-1.0, Math.min(1.0, turnPower));
        }


        double error = rp.
    }



    public void tuningMode(PanelsTelemetry pt) {
        motor.setVelocityPIDFCoefficients(motorKp, motorKi, motorKd, motorKf);


        pt.getFtcTelemetry().addData("Turret Motor Speed", motor.getVelocity());
        pt.getFtcTelemetry().addData("Turret Motor Target Speed", lastSpeed);
        pt.getFtcTelemetry().addData("Turret Servo Rotate Power", double);

        pt.getFtcTelemetry().addData("Turret Servo Target Position", double);

    }


}

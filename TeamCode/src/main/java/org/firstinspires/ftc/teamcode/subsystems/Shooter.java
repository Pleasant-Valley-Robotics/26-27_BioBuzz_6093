package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
public class Shooter {
    private final DcMotorEx motor;
    private int lastSpeed = 0;

    public static double kP = 90.0;
    public static double kI = 0.13;
    public static double kD = 0.5;
    public static double kF = 10.75;

    public Shooter(HardwareMap h) {
        motor = h.get(DcMotorEx.class, "turretMotor");

        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setVelocityPIDFCoefficients(kP, kI, kD,kF);
    }

    public void updatePIDF() {
        motor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
    }

    public void setTPS(int t) {
        lastSpeed = t;
        motor.setVelocity(t);
    }

    public boolean atSpeed() {
        if (lastSpeed == 0) {return false;}

        int tolerance = 20;
        return (Math.abs(motor.getVelocity() - lastSpeed) <= tolerance);
    }
}

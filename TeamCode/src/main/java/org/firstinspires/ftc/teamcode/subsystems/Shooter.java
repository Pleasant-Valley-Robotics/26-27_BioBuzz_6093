package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.controllers.Controller;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

@Config
public class Shooter {
    private final CachedMotor motor;
    private int targetVelocity = 0;

    public static double kP = 0.0025;
    public static double kI = 0;
    public static double kD = 0;
    public static double kV = 0.000376; // This is feedforward, it's 1.0/maxTPS
    private Controller shooterController;


    public Shooter(HardwareMap h) {
        motor = new CachedMotor(h.get(DcMotorEx.class, "shooterMotor"), 0.005);

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        updatePIDFController();
    }

    public void updatePIDFController() {
        shooterController = Controller.pid(kP, kI, kD).plus(Controller.proportionalFeedforward(kV));

    }

    public void setPIDFCoefficients(double p, double i, double d, double v) {
        kP = p;
        kI = i;
        kD = d;
        kV = v;

        updatePIDFController();
    }

    public void setVelocity(int velocity, double voltage) {
        double currentVelocity = motor.raw().getVelocity();
        double error = velocity - currentVelocity;

        double rawPower = shooterController.calculate(velocity, error);
        double compensatedPower = rawPower * (13.0 / voltage);

        compensatedPower = Range.clip(compensatedPower, -1.0, 1.0);
        motor.setPower(compensatedPower);

        targetVelocity = velocity;
    }

    public double getTPS() {
        return motor.raw().getVelocity();
    }

    public boolean atSpeed() {
        return targetVelocity != 0 && Math.abs(getTPS() - targetVelocity) < 20;
    }

    public void stop() {
        motor.setPower(0);
    }
}

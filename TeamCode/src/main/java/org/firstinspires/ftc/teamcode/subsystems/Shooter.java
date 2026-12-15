package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.controllers.Controller;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

@Configurable
public class Shooter {
    private final CachedMotor motor;
    private int targetVelocity = 0;

    public static double kP = 90.0 / 32767;
    public static double kI = 0.0 / 32767;
    public static double kD = 0.0 / 32767;
    public static double kV = 12.5/ 32767; // This is feedforward, it's 1.0/maxTPS
    private Controller shooterController;


    public Shooter(HardwareMap h) {
        motor = new CachedMotor(h.get(DcMotorEx.class, "shooterMotor"), 0.005);

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motor.setDirection(DcMotorSimple.Direction.FORWARD);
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
        double compensatedPower = rawPower * (13.0 / currentVelocity);

        compensatedPower = Range.clip(compensatedPower, -1.0, 1.0);
        motor.setPower(compensatedPower);

        targetVelocity = velocity;
    }

    public double getTPS() {
        return motor.raw().getVelocity();
    }

    public boolean atSpeed() {
        return Math.abs(getTPS() - targetVelocity) < 20;
    }

    public void stop() {
        setVelocity(0, 0);
    }
}

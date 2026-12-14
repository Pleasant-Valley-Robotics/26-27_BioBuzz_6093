package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.loop;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

public class ShooterAuto {
    private final DcMotorEx shootMotor;
    // CRServo stands for Continuous Rotation Servo.
    // Most of the functions are the same, but the way they are sent to the robot changes
    private final CRServo windmillServo;
    private final Servo light;

    private double lastVelocity = 0;

    public static double kP = .0038666585283974730674153874325;
    public static double kI = 0.0 / 32767;
    public static double kD = 0.0 / 32767;
    public static double kV = 0.0003794814; // This is feedforward, it's 1.0/maxTPS
    private Controller shooterController;


    public ShooterAuto(HardwareMap h) {
        shootMotor = h.get(DcMotorEx.class, "shootMotor");
        windmillServo = h.get(CRServo.class, "windmillServo");
        light = h.get(Servo.class, "light");



        shootMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shootMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);
        shootMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shootMotor.setVelocityPIDFCoefficients(90, 0.13, 0.5, 10.75);
    }


    public void windmillSetPower(double power) {
        windmillServo.setPower(power);
    }

    public void setVelocity(int velocity) {
        shootMotor.setVelocity(velocity);

    }

    public void stop() {
        shootMotor.setPower(0);
        windmillServo.setPower(0);
    }

    public double getVelocity() {
        return shootMotor.getVelocity();
    }

    // Go to intake.java if you want an explanation on pedro pathing commands

    public Command setVelocityC(int velocity) {
        return instant(() -> setVelocity(velocity));
    }

    public Command windmillSetPowerC(double power) {
        return instant(() -> windmillSetPower(power));
    }

    public Command stopC() {
        return instant(this::stop);
    }

    // This function return a sequential command, which is basically a collection of other commands run one after another

    public Command shootAllC(int velocity, int msToRun) {
        return sequential(
                setVelocityC(velocity),
                waitMs(100),
                windmillSetPowerC(.3),
                waitMs(msToRun),
                stopC()
        );
    }

}

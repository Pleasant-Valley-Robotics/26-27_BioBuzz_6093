package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.controllers.Controller;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.loop;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;

import java.util.ArrayList;
public class Shooter {
    private final CachedMotor shootMotor;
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


    public Shooter(HardwareMap h) {
        shootMotor = new CachedMotor(h.get(DcMotorEx.class, "shootMotor"), 0.005);
        windmillServo = h.get(CRServo.class, "windmillServo");
        light = h.get(Servo.class, "light");



        shootMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shootMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);
        // RUN_USING_ENCODER makes the motor send back feedback on how fast it's running
        // Using that feedback, the robot will adjust to try to reach it's target velocity using PIDF coefficients

        //PIDF is it's whole big thing, look it up if you wanna know more
        // We use pedro pathing's Controllers in order to get more control out of pidf
        // In this case we will scale our controller output by battery voltage to keep it consistent
        updatePIDFController();
    }

    // This isn't used at all right now, but it was used when finding PIDF to update the motor every loop
    public void setPIDFCoefficients(double p, double i, double d, double v) {
        kP = p;
        kI = i;
        kD = d;
        kV = v;

        updatePIDFController();
    }

    public void updatePIDFController() {
        shooterController = Controller.pid(kP, kI, kD).plus(Controller.proportionalFeedforward(kV));

    }
    public void windmillSetPower(double power) {
        windmillServo.setPower(power);
    }

    public boolean atSpeed() {
        return Math.abs(getVelocity() - lastVelocity) < 20;
    }
    public void setVelocity(int velocity, double voltage) {
        double currentVelocity = shootMotor.raw().getVelocity();
        double error = velocity - currentVelocity;

        double rawPower = shooterController.calculate(velocity, error);
        double compensatedPower = rawPower * (12.0 / voltage);

        compensatedPower = Range.clip(compensatedPower, -1.0, 1.0);
        shootMotor.setPower(compensatedPower);
        // We save our last velocity so that the light can have a target velocity to determine if we really are at speed or not
        lastVelocity = velocity;
    }

    public void setLight(double power) {
        light.setPosition(power);
    }

    public void updateLight(boolean active, boolean swapColor) {
        if (active) {
            if (lastVelocity < 0) {
                light.setPosition(.7); // This is like purple for backwards
            } else if (atSpeed()) { // If our velocity is within 50 tps of our target
                if (swapColor) {
                    light.setPosition(.3); // RED
                } else {
                    // The secondary driver can choose to turn off lights altogether if they feel that other teams are playing defense based on the light
                    light.setPosition(0); // power off
                }
            }
        } else {
            light.setPosition(0);  // power off
        }
    }

    public void stop() {
        shootMotor.setPower(0);
        windmillServo.setPower(0);
    }

    public double getVelocity() {
        return shootMotor.raw().getVelocity();
    }

    // Go to intake.java if you want an explanation on pedro pathing commands
    public Command updateLightC(boolean active, boolean swapColor) {
        return instant(() -> updateLight(active, swapColor));
    }
    public Command setLightC(double power) {
        return instant(() ->setLight(power));
    }

    public Command setVelocityC(int velocity, double voltage) {
        return lazy(() -> instant(() -> setVelocity(velocity, voltage)));
    }

    public Command windmillSetPowerC(double power) {
        return instant(() -> windmillSetPower(power));
    }

    public Command stopC() {
        return instant(this::stop);
    }

    // This function return a sequential command, which is basically a collection of other commands run one after another

    public Command shootAllC(int velocity, double voltage, int msToRun) {
        return race(
                loop(
                    lazy(() ->setVelocityC(velocity, voltage))
                ),
                sequential(
                    windmillSetPowerC(.4),
                    waitMs(msToRun),
                    stopC()
                )
        );
    }

}

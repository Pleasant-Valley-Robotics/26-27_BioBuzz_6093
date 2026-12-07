package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.tools.Storage;

public class Turret {

    private final DcMotorEx motor;
    private final CRServo servo1;
    private final CRServo servo2;

    private final DcMotorEx encoderQ;
    private final AnalogInput encoderA;
    private final DigitalChannel lazerBreak; // I don't know what this is for
    private final DigitalChannel limitSwitch; // Or this

    private int lastSpeed = 0;
    private double startHeading;

    // TUNABLE VARIABLES
    // Remove these later!! (or maybe don't idk)
    public static double ZERO_OFFSET = 0; // IN DEGREES!!!!!!

    public static double motorKp = 90.0;
    public static double motorKi = 0.13;
    public static double motorKd = 0.5;
    public static double motorKf = 10.75;

    public static double servoKpOdo = 0.00277;

    public static double servoKpLL = 0.0367;
    public static double maxTurnLL = 0.5;


    public Turret(HardwareMap h) {
        motor = h.get(DcMotorEx.class, "turretMotor");
        servo1 = h.get(CRServo.class, "turretServo1");
        servo2 = h.get(CRServo.class, "turretServo2");

        encoderQ = h.get(DcMotorEx.class, "turretEncoderQuad");
        encoderA = h.get(AnalogInput.class, "turretEncoderAnalog");
        lazerBreak = h.get(DigitalChannel.class, "turretLazerBreak");
        limitSwitch = h.get(DigitalChannel.class, "turretLimitSwitch");


        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        encoderQ.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoderQ.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        lazerBreak.setMode(DigitalChannel.Mode.INPUT);
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);

        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        servo1.setDirection(DcMotorSimple.Direction.FORWARD);
        servo2.setDirection(DcMotorSimple.Direction.REVERSE);

        motor.setVelocityPIDFCoefficients(motorKp, motorKi, motorKd, motorKf);
        startHeading = getAnalogPosition();
    }

    public void updatePIDF() {
        motor.setVelocityPIDFCoefficients(motorKp, motorKi, motorKd, motorKf);
    }

    public void setTurretSpeed(int speed) {
        lastSpeed = speed;
        motor.setVelocity(speed);
    }

    public double getCombinedHeading(double robotHeading) {
        return robotHeading + getQuadPosition();
    }

    public double autoAimOdo(double robotHeading, double targetHeading) {
        double error = AngleUnit.normalizeDegrees(targetHeading - getCombinedHeading(robotHeading));
        double turnPower = Range.clip(error * servoKpOdo, -1.0, 1.0);
        servo1.setPower(turnPower);
        servo2.setPower(turnPower);

        return turnPower;

    }

    public double autoAimLL(double visionError) { // Robot pose, target pose
        if (visionError != -9999) {
            double turnPower = servoKpLL * visionError;
            turnPower = Range.clip(turnPower, -maxTurnLL, maxTurnLL);

            servo1.setPower(turnPower);
            servo2.setPower(turnPower);
            return turnPower;
        }

        servo1.setPower(0);
        servo2.setPower(0);
        return 0.0;
    }

    public boolean atSpeed() {
        int tolerance = 20;
        return (Math.abs(motor.getVelocity() - lastSpeed) <= tolerance);
    }

    public void setStartHeading(double h) {
        Storage.turretStartHeading = h;
    }
    public double resetStartHeading() {
        startHeading = getAnalogPosition();
        encoderQ.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoderQ.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        return startHeading;
    }

    public double getQuadPosition() {
        double gearRatio = 1.0/3.0;
        return startHeading + (encoderQ.getCurrentPosition() / 4096.0) * 360 * gearRatio;
    }

    public double getAnalogPosition() {
        double voltage = 0;
        int timesToPoll = 5;

        for (int i = 0; i < timesToPoll; i++) {
            voltage += Range.clip(encoderA.getVoltage(), 0.0, 3.2);
        }

        double degrees = ((voltage / timesToPoll) / 3.2) * 360;
        return (degrees - ZERO_OFFSET + 360) % 360;
    }
}

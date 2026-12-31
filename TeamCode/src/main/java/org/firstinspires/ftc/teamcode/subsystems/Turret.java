package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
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
import org.firstinspires.ftc.teamcode.utils.CachedCRServo;

import java.sql.Time;

@Config
public class Turret {

    private final CachedCRServo servo1;
    private final CachedCRServo servo2;

    private final DcMotorEx encoderQ;
    private final AnalogInput encoderA;
    private final DigitalChannel limitSwitch; // This is a magnetic limit switch
    private final DigitalChannel lazerBreak; // I don't know what this is for

    private double startHeading;

    // TUNABLE VARIABLES
    // Remove these later!! (or maybe don't idk)
    public static double ZERO_OFFSET = 0; // IN DEGREES!!!!!!
    public static double ENCODER_GEAR_RATIO = 1.0/3.0;
    public static double TICKS_PER_REV = 4096.0;



    public static double servoKp = 0.00875;
    public static double servoKs = .010;

    public static double servoKpLL = 0.0367;
    public static double maxTurnLL = 0.5;

    public static double LEFT_BOUNDS = -120;
    public static double RIGHT_BOUNDS = 70;

    public Turret(HardwareMap h) {
        servo1 = new CachedCRServo(h.get(CRServo.class, "turretServo1"), 0.003);
        servo2 = new CachedCRServo(h.get(CRServo.class, "turretServo2"), 0.003);

        encoderQ = h.get(DcMotorEx.class, "turretEncoderQuad");
        encoderA = h.get(AnalogInput.class, "turretEncoderAnalog");
        lazerBreak = h.get(DigitalChannel.class, "turretLazerBreak");
        limitSwitch = h.get(DigitalChannel.class, "turretLimitSwitch");

        encoderQ.setDirection(DcMotorSimple.Direction.REVERSE);
        encoderQ.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoderQ.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        lazerBreak.setMode(DigitalChannel.Mode.INPUT);
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);


        servo1.setDirection(DcMotorSimple.Direction.REVERSE);
        servo2.setDirection(DcMotorSimple.Direction.REVERSE);

        startHeading = Storage.turretStartHeading;

        //startHeading = getAnalogPosition();
    }

    public boolean correctPositionForAuto(boolean override) {
        if (override) {
            return true;
        }

        if (lazerBreak.getState()) {
            throw new RuntimeException("You aren't lined up with the magnet, either fix it or override it by holding a on gamepad1");
        }
        return false;
    }


    public double getCombinedHeading(double robotHeading, double quadPosition) {
        return AngleUnit.normalizeDegrees(robotHeading + quadPosition);
    }

    public double findAutoAimPower(double robotHeading, double targetHeading) {
        double quadPosition = getQuadPosition();
        double targetQuadPosition = AngleUnit.normalizeDegrees(targetHeading - robotHeading);

        targetQuadPosition = Range.clip(targetQuadPosition, LEFT_BOUNDS, RIGHT_BOUNDS);

        double error = AngleUnit.normalizeDegrees(quadPosition - targetQuadPosition);


        double tolerance = 2.5;
        double turnPower = 0;
        if (Math.abs(error) > tolerance) {
            if (error < 0) {
                turnPower = -servoKs + Range.clip(error * servoKp, -1.0, 1.0);
            } else {
                turnPower = servoKs + Range.clip(error * servoKp, -1.0, 1.0);
            }
        }
        return turnPower;
    }

    public double autoAimLL(double visionError) { // Robot pose, target pose
        if (!Double.isNaN(visionError)) {
            double turnPower = servoKpLL * visionError;
            turnPower = Range.clip(turnPower, -maxTurnLL, maxTurnLL);

            setServoPowers(turnPower);
            return turnPower;
        }

        setServoPowers(0);
        return 0.0;
    }



    public void setStartHeading(double h) {
        startHeading = h;
        Storage.turretStartHeading = h;
    }

    public double getQuadPosition() {
        return AngleUnit.normalizeDegrees(startHeading + (encoderQ.getCurrentPosition() / TICKS_PER_REV) * 360 * ENCODER_GEAR_RATIO);
    }

    public double getAnalogPosition() {
        double degrees = (encoderA.getVoltage() / 3.2) * 360;
        return ((degrees - ZERO_OFFSET) % 360 + 360) % 360 * ENCODER_GEAR_RATIO;
    }

    public void saveToStorage() {
        Storage.turretStartHeading = getQuadPosition();
    }

    public void setServoPowers(double power) {
        servo1.setPower(power);
        servo2.setPower(power);
    }

    public void stop() {
        setServoPowers(0);
    }
}

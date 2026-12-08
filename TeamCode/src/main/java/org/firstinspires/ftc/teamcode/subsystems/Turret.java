package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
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

@Configurable
public class Turret {

    //TODO:
    // We gotta add a way to rezero this during teleop
    // We also need to eventual add the lazer break or limit swtich

    private final CachedCRServo servo1;
    private final CachedCRServo servo2;

    private final DcMotorEx encoderQ;
    private final AnalogInput encoderA;
    private final DigitalChannel lazerBreak; // I don't know what this is for
    private final DigitalChannel limitSwitch; // Or this

    private double startHeading;

    // TUNABLE VARIABLES
    // Remove these later!! (or maybe don't idk)
    public static double ZERO_OFFSET = 0; // IN DEGREES!!!!!!
    public static double ENCODER_GEAR_RATIO = 1.0/3.0;
    public static double TICKS_PER_REV = 4096.0;



    public static double servoKpOdo = 0.00544;

    public static double servoKpLL = 0.0367;
    public static double maxTurnLL = 0.5;


    public Turret(HardwareMap h) {
        servo1 = new CachedCRServo(h.get(CRServo.class, "turretServo1"), 0.003);
        servo2 = new CachedCRServo(h.get(CRServo.class, "turretServo2"), 0.003);

        encoderQ = h.get(DcMotorEx.class, "turretEncoderQuad");
        encoderA = h.get(AnalogInput.class, "turretEncoderAnalog");
        lazerBreak = h.get(DigitalChannel.class, "turretLazerBreak");
        limitSwitch = h.get(DigitalChannel.class, "turretLimitSwitch");


        encoderQ.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoderQ.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        lazerBreak.setMode(DigitalChannel.Mode.INPUT);
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);


        servo1.setDirection(DcMotorSimple.Direction.FORWARD);
        servo2.setDirection(DcMotorSimple.Direction.REVERSE);

        startHeading = Double.isNaN(Storage.turretStartHeading) ? getAnalogPosition() : Storage.turretStartHeading;
    }





    public double getCombinedHeading(double robotHeading) {
        return AngleUnit.normalizeDegrees(robotHeading + getQuadPosition());
    }

    public double autoAimOdo(double robotHeading, double targetHeading) {
        double error = AngleUnit.normalizeDegrees(targetHeading - getCombinedHeading(robotHeading));
        double turnPower = Range.clip(error * servoKpOdo, -1.0, 1.0);
        servo1.setPower(turnPower);
        servo2.setPower(turnPower);

        return turnPower;

    }

    public double autoAimLL(double visionError) { // Robot pose, target pose
        if (!Double.isNaN(visionError)) {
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



    public void setStartHeading(double h) {
        startHeading = h;
        Storage.turretStartHeading = h;
    }

    public double getQuadPosition() {

        return startHeading + (encoderQ.getCurrentPosition() / TICKS_PER_REV) * 360 * ENCODER_GEAR_RATIO;
    }

    public double getAnalogPosition() {
        double degrees = (encoderA.getVoltage() / 3.2) * 360;
        return ((degrees - ZERO_OFFSET) % 360 + 360) % 360 * ENCODER_GEAR_RATIO;
    }

    public void saveToStorage() {
        Storage.turretStartHeading = getQuadPosition();
    }

    public void stop() {
        servo1.setPower(0);
        servo2.setPower(0);
    }
}

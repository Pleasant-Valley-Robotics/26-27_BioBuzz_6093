package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

//import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.CachedServo;

//@Configurable
public class Intake {
    private final CachedMotor intakeMotor;
    private final CachedServo intakeServo;
    private final DigitalChannel limitSwitch;

    // TUNABLE VARIABLES
    private final double DOWN_POSE = 0.3;
    private final double
            UP_POSE = 0.6;

    public Intake(HardwareMap h) {
        intakeMotor = new CachedMotor(h.get(DcMotorEx.class, "intakeMotor"), 0.035);
        intakeServo = new CachedServo(h.get(Servo.class, "intakeServo"), 0.001);
        limitSwitch = h.get(DigitalChannel.class, "intakeLimitSwitch");

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeServo.setDirection(Servo.Direction.FORWARD);
        limitSwitch.setMode(DigitalChannel.Mode.INPUT);

        // Make sure we set our motor directions
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void setPower(double power) {
        intakeMotor.setPower(power);
    }

    public void flowerIntakeUp() {
        intakeServo.setPosition(UP_POSE);
    }

    public void flowerIntakeDown() {
        intakeServo.setPosition(DOWN_POSE);
    }

    public double getServoPose() {
        return intakeServo.raw().getPosition();
    }

    public double getPower() {
        return intakeMotor.raw().getPower();
    }


}

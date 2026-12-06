package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;



public class Intake {
    private final DcMotorEx intakeMotor;

    public Intake(HardwareMap h) {
        intakeMotor = h.get(DcMotorEx.class, "intakeMotor");

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Make sure we set our motor directions
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);


        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double power) {
        intakeMotor.setPower(power);
    }

    public void stop() {
        setPower(0);
    }

    public Command setPowerC(double power) { // Returns an instant(). An instant command runs once normal function instantly.
        return instant(() -> // Doing this lambda converts our java function into a pedro pathing command
                setPower(power)
        );
    }

    public Command stopC() {
        // When you don't need any parameters, you can do this::function.
        return instant(this::stop);
    }
    public double getPower() {return intakeMotor.getPower();}


}

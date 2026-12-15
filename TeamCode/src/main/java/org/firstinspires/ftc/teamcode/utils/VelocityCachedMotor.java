package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class VelocityCachedMotor {
    // These are bad. Don't use them. Use a normal cached motor with pedro's pidf controller instead
    private final DcMotorEx motor;

    private double velocity = 0;
    private final double velocityThreshold;
    private DcMotor.ZeroPowerBehavior zeroPowerBehavior;
    private DcMotorSimple.Direction direction;
    private DcMotor.RunMode runMode;
    private PIDFCoefficients coefficients;

    public VelocityCachedMotor(DcMotorEx motor, double velocityThreshold) {
        this.motor = motor;
        this.velocityThreshold = velocityThreshold;
    }

    public void setVelocity(double velocity) {
        if (Double.isNaN(velocity) || Double.isInfinite(velocity)) return;

        boolean exceedsThreshold = Math.abs(this.velocity - velocity) >= velocityThreshold;
        boolean switchesSigns = Math.signum(this.velocity) != Math.signum(velocity);

        if (exceedsThreshold || switchesSigns) {
            this.velocity = velocity;
            motor.setVelocity(velocity);
        }
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (zeroPowerBehavior != behavior) {
            zeroPowerBehavior = behavior;
            motor.setZeroPowerBehavior(behavior);
        }
    }

    public void setDirection(DcMotorSimple.Direction direction) {
        if (this.direction != direction) {
            this.direction = direction;
            motor.setDirection(direction);
        }
    }

    public void setMode(DcMotor.RunMode mode) {
        if (this.runMode != mode) {
            this.runMode = mode;
            motor.setMode(mode);
        }
    }

    public void setVelocityPIDF(PIDFCoefficients coefficients) {
        if (this.coefficients != coefficients) {
            this.coefficients = coefficients;
            motor.setVelocityPIDFCoefficients(coefficients.p, coefficients.i, coefficients.d, coefficients.f);
        }
    }

    public DcMotorEx raw() {
        return motor;
    }
}
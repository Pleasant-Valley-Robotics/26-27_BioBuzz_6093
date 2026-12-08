package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class CachedCRServo {
    private final CRServo servo;

    private double power = 0;
    private final double powerThreshold;
    private DcMotorSimple.Direction direction;

    public CachedCRServo(CRServo servo, double powerThreshold) {
        this.servo = servo;
        this.powerThreshold = powerThreshold;
    }

    public void setPower(double power) {
        if (Double.isNaN(power) || Double.isInfinite(power)) return;

        double desired = Utils.clamp(power, -1, 1);

        boolean exceedsThreshold = Math.abs(this.power - desired) >= powerThreshold;
        boolean switchesSigns = Math.signum(this.power) != Math.signum(desired);

        if (exceedsThreshold || switchesSigns) {
            this.power = desired;
            servo.setPower(desired);
        }
    }

    public void setDirection(DcMotorSimple.Direction direction) {
        if (this.direction != direction) {
            this.direction = direction;
            servo.setDirection(direction);
        }
    }

    public CRServo raw() {
        return servo;
    }
}

package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.utils.Utils;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

public class CachedServo {
    private final Servo servo;

    private double position = 0;
    private final double positionThreshold;
    private Servo.Direction direction;

    public CachedServo(Servo servo, double positionThreshold) {
        this.servo = servo;
        this.positionThreshold = positionThreshold;
    }

    public void setPosition(double position) {
        if (Double.isNaN(position) || Double.isInfinite(position)) return;

        double desired = Utils.clamp(position, -1, 1);

        boolean exceedsThreshold = Math.abs(this.position - desired) >= positionThreshold;
        boolean switchesSigns = Math.signum(this.position) != Math.signum(desired);

        if (exceedsThreshold || switchesSigns) {
            this.position = desired;
            servo.setPosition(desired);
        }
    }

    public void setDirection(Servo.Direction direction) {
        if (this.direction != direction) {
            this.direction = direction;
            servo.setDirection(direction);
        }
    }

    public Servo raw() {
        return servo;
    }
}

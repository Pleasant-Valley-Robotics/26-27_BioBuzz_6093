package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import java.util.Collections;
import java.util.Map;

public class HDrive implements Drivetrain {
    private final Mecanum mecanum;
    public final HDriveConfig config;
    private final CachedMotor hDriveMotor;
    public double wheelPower = 0.0;

    private double powerScale = 1.0;
    private DrivePowers drivePowers = DrivePowers.zero();

    public HDrive(HardwareMap h, MecanumConfig mecanumConfig, HDriveConfig hDriveConfig) {
        mecanum = new Mecanum(h, mecanumConfig);
        config = hDriveConfig;
        double powerDeadband = config.powerThreshold.get();

        hDriveMotor = new CachedMotor(h.get(DcMotorEx.class, config.motorName.get()), powerDeadband);

        hDriveMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        hDriveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        return mecanum.maxScaling(current, delta);
    }


    @Override
    public void drive(DrivePowers powers, boolean manual) {
        double s = powers.strafe();
        mecanum.drive(powers, manual);

        double hPower =  s * config.speedRatio.get();
        if (Math.abs(s) > config.hCutoff.get()) {hPower = 0;}

        wheelPower = Range.clip(hPower, -1.0, 1.0);
        hDriveMotor.setPower(wheelPower);
    }


    @Override
    public void stop() {
        stop(false);
    }

    @Override
    public void stop(boolean brake) {
        mecanum.stop(brake);
        hDriveMotor.setPower(0);
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = mecanum.debug();

        map.put("HDriveWheelPower", wheelPower);

        return map;
    }


    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        return mecanum.interpolateVelocity(xRadius, yRadius, theta);
    }
}

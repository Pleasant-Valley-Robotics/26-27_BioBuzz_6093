package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.pedropathing.tuning.autotune.Display;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.function.Function;

public class HDriveTuner extends Procedure {
    Function<HardwareMap, Localizer> localizerFunction;
    Function<HardwareMap, Drivetrain> mecanumFunction;
    public HDriveTuner(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> mecanumFunction) {
        super("H-Drive Tuner", "Ethan's procedure to get H-Drive values");
        this.localizerFunction = localizerFunction;
        this.mecanumFunction = mecanumFunction;
    }

    @Override
    public void run() throws InterruptedException {
        Inputs motorInput = inputs("H-Drive Motor Name", "Enter the H-Drive name as it appears in the hardware map");
        Inputs.Field<String> motorName = motorInput.s("H-Drive Name");
        awaitInputs(motorInput);

        confirmation("Motor Direction", "The H-Drive motor will spin. Afterward, enter whether it spun forward or reversed.");
        Direction motorDirection = testMotor("H-Drive", motorName.get());

        Inputs distanceInput = inputs("Distance", "The distance to drive in inches for the Max Achievable Forward and Strafe Identifiers");
        Inputs.Field<Double> distance = distanceInput.d("Distance").withDefault(48.0);
        awaitInputs(distanceInput);

        double mecanumStrafeVelocity = step(new MecanumStrafeVelocity(localizerFunction, mecanumFunction, distance.get()));
        double hDriveStrafeVelocity = step(new HDriveStrafeVelocity(localizerFunction, motorName.get(), motorDirection, distance.get()));

        double speedRatio = mecanumStrafeVelocity / hDriveStrafeVelocity;
        double hDriveCutoff = 1 / speedRatio;

        result("hDriveName", motorName.get());
        result("hDriveDirection", motorDirection);
        result("speedRatio", speedRatio);
        result("hDriveCutoff", hDriveCutoff);

        code(Language.JAVA,
                "public static HDriveConfig drivetrainConfig = new HDriveConfig c -> {\n" +
                "    c.motorName.set(\"" + motorName.get() + "\");\n" +
                "    c.motorDirection.set(DcMotorSimple.Direction." + motorDirection + ");\n" +
                "    c.speedRatio.set(" + speedRatio + ");\n" +
                "    c.hDriveCutoff.set(" + hDriveCutoff + ");\n"
                );

    }

    private Direction testMotor(String displayName, String hardwareName) throws InterruptedException {
        runOpMode(new SpinMotor(displayName, hardwareName));

        Inputs inputs = inputs(displayName, "Determine the " + displayName.toLowerCase() + " motor direction.");
        Inputs.Field<Direction> directionField = inputs.e("Which way did the motor spin?", Direction.class);
        awaitInputs(inputs);


        return directionField.get();
    }

    static class HDriveSpinMotor extends TuningOpMode<Void> {
        private final String name;

        public HDriveSpinMotor(String displayName, String hardwareName) {
            super(displayName, "The " + displayName.toLowerCase() + " motor will spin. Click stop when you know if it is spinning forward (to the LEFT) or reversed.", true);
            this.name = hardwareName;
        }

        @SuppressWarnings("StatementWithEmptyBody")
        @Override
        protected Void runTuningOpMode() {
            DcMotor motor = hardwareMap.dcMotor.get(name);
            waitForStart();
            motor.setPower(0.5);
            while (opModeIsActive()) {
            }
            motor.setPower(0);
            return null;
        }
    }


/**
 * Runs one step. If it fails, the tuning stops with the step's name and reason instead of the
 * exception ending the procedure without a message.
 */
    private <T> T step(TuningOpMode<T> opMode) throws InterruptedException {
        try {
            return runOpMode(opMode);
        } catch (RuntimeException e) {
            abort(opMode.name + " failed: " + e.getMessage());
            throw e; // not reached: abort() throws
        }
    }

    static class HDriveStrafeVelocity extends TuningOpMode<Double> {
        private final Function<HardwareMap, Localizer> localizerFunction;
        private final String motorName;
        private final DcMotorSimple.Direction motorDirection;
        private final double distance;
        private static final int RECORD_NUMBER = 10;

        HDriveStrafeVelocity(Function<HardwareMap, Localizer> localizerFunction, String motorName,
                       Direction direction, double distance) {
            super("H-Drive - Max Strafe Velocity", "A tuner for maximum achievable strafe velocity for H-Drive only. This will drive left for " + distance + " inches and then likely drift past that position.", false);
            this.localizerFunction = localizerFunction;
            this.motorName = motorName;
            this.motorDirection = DcMotorSimple.Direction.valueOf(direction.name()); // FORWARD / REVERSE
            this.distance = distance;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            CachedMotor motor = new CachedMotor(hardwareMap.get(DcMotorEx.class, motorName), 0.01);
            motor.setDirection(motorDirection);

            ArrayDeque<Double> velocities = new ArrayDeque<>();
            for (int i = 0; i < RECORD_NUMBER; i++) velocities.add(0.0);

            localizer.setPose(Pose.zero());
            localizer.update();

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();

            motor.setPower(1.0);
            while (!isStopRequested() && Math.abs(localizer.pose().y()) <= distance) {
                localizer.update();
                velocities.addLast(Math.abs(localizer.twist().toVector2D().y()));
                velocities.removeFirst();
            }
            motor.setPower(0);

            double sum = 0;
            for (double v : velocities) sum += v;
            return sum / velocities.size();
        }
    }

    static class MecanumStrafeVelocity extends TuningOpMode<Double> {
        Function<HardwareMap, Localizer> localizerFunction;
        Function<HardwareMap, Drivetrain> drivetrainFunction;
        double distance;
        private final ArrayDeque<Double> velocities = new ArrayDeque<>();
        public static double RECORD_NUMBER = 10;

        public MecanumStrafeVelocity(Function<HardwareMap, Localizer> localizerFunction, Function<HardwareMap, Drivetrain> drivetrainFunction, double distance) {
            super("Mecanum - Max Strafe Velocity", "A tuner for finding the maximum achievable strafe velocity for mecanum drive only. This will drive left for " + distance + " inches and then likely drift past that position.", false);
            this.localizerFunction = localizerFunction;
            this.drivetrainFunction = drivetrainFunction;
            this.distance = distance;
        }

        @Override
        protected Double runTuningOpMode() throws InterruptedException {
            Localizer localizer = localizerFunction.apply(hardwareMap);
            Drivetrain drivetrain = drivetrainFunction.apply(hardwareMap);

            boolean end = false;

            localizer.setPose(Pose.zero());
            localizer.update();

            DrivePowers power = new DrivePowers(0,1,0);

            for (int i = 0; i < RECORD_NUMBER; i++) {
                velocities.add(0.0);
            }

            Thread.sleep(1000);
            waitForStart();
            localizer.setPose(Pose.zero());
            localizer.update();

            while (!end) {
                localizer.update();
                if (Math.abs(localizer.pose().y()) > distance) {
                    end = true;
                    drivetrain.stop();
                } else {
                    drivetrain.drive(power, false);
                    double currentVelocity = Math.abs(localizer.twist().toVector2D().y());
                    velocities.addLast(currentVelocity);
                    velocities.removeFirst();
                }
            }

            drivetrain.stop();
            double average = 0;
            for (double velocity : velocities) {
                average += velocity;
            }
            average /= velocities.size();
            return average;
        }
    }
}
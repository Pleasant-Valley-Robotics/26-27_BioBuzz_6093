package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.tools.DriveTools;
import org.firstinspires.ftc.teamcode.tools.MathTools;
import org.firstinspires.ftc.teamcode.tools.PoseLibrary;
import org.firstinspires.ftc.teamcode.tools.Storage;

@Configurable
@TeleOp(name="Tuning Teleop")
public class TuningTeleop extends OpMode {
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Turret turret;
    private Shooter shooter;
    private Vision vision;



    public static boolean testingFollower = true;
    public static boolean testingIntake = false;
        public static double intakePower = 0.0;
        public static boolean useFlowerIntake = false;
    public static boolean testingTransfer = false;
        public static double transferPower = 0.0;
        public static boolean useTransferServo = false;
    public static boolean testingTurret = false;
        public static int turretSpeed = 0;
    public static boolean testingVision = false;



    public void init() {
        Storage.turretStartHeading = Double.NaN;

        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        vision = new Vision(hardwareMap);
        telemetry.addLine("This OpMode requires Panels to work correctly. If you don't have it started, do that first");
        telemetry.update();
    }

    public void loop() {
        if (testingFollower) {
            telemetry.addLine("You can drive the robot with gamepad1");
            telemetry.addLine("Reset pose in the corner with b");
            double forward = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double rotate = -gamepad1.right_stick_x;

            if (gamepad1.bWasPressed()) {follower.setPose(PoseLibrary.gardenCorner);}

            ManualDrive.driveOrHold(follower, forward, strafe, rotate);

            telemetry.addData("Robot Position", follower.pose());
            telemetry.addData("Robot Velocity", follower.velocity());
            telemetry.addLine();
        }

        if (testingIntake) {
            telemetry.addLine("You can control intake power with gamepad2 l-stick y or Panels");
            if (intakePower == 0) {
                double power = gamepad2.left_stick_y;
                intake.setPower(power);
            } else {
                intake.setPower(intakePower);
            }

            telemetry.addData("Intake power", intake.getPower());


            if (useFlowerIntake) {
                telemetry.addLine("You can control flower intake up or down with gamepad2 dpad up or down");
                if (gamepad2.dpadUpWasPressed()) {
                    intake.flowerIntakeUp();
                }
                if (gamepad2.dpadDownWasPressed()) {
                    intake.flowerIntakeDown();
                }

                telemetry.addData("Current intake servo position", intake.getServoPose());
            }
            telemetry.addLine();
        }

        if (testingTransfer) {
            telemetry.addLine("Control the transfer power with Panels");
            transfer.setPower(transferPower);

            telemetry.addData("Transfer Power", transferPower);

            if (useTransferServo) {
                telemetry.addLine("Control the transfer servo with gamepad2 dpad left or right");
                if (gamepad2.dpadRightWasPressed()) {
                    transfer.openTransfer();
                }
                if (gamepad2.dpadLeftWasPressed()) {
                    transfer.closeTransfer();
                }

                telemetry.addData("Current transfer servo position", transfer.getServoPose());
            }
            telemetry.addLine();
        }

        if (testingTurret) {

            telemetry.addLine("Turret motor speed can be configured in panels");
            shooter.setTPS(turretSpeed);
            shooter.updatePIDF();

            if (!testingVision) {
                telemetry.addLine("Turret is auto aiming with odometry only");

                double robotHeadingDegrees = Math.toDegrees(follower.pose().heading());

                double targetHeading = Math.toDegrees(DriveTools.findAutoLockingAngle(follower));
                double turnPower = turret.autoAimOdo(robotHeadingDegrees, targetHeading);

                telemetry.addData("Target Heading", targetHeading);
                telemetry.addData("Current Combined Heading", turret.getCombinedHeading(robotHeadingDegrees))   ;
                telemetry.addData("Turn Power", turnPower);

            } else {
                telemetry.addLine("Turret is auto aiming with limelight");
                double rawVisionError = vision.findErrorForAutoLocking(Storage.color, DriveTools.isFar(follower));
                double turnPower = turret.autoAimLL(rawVisionError);

                if (Double.isNaN(rawVisionError)) {
                    telemetry.addLine("Limelight doesn't see any aprilTags");
                } else {
                    telemetry.addData("Raw Vision Error", rawVisionError);
                    telemetry.addData("Turret Turn Power", turnPower);
                }
            }

            telemetry.addData("Turret quad angle", turret.getQuadPosition());
            telemetry.addData("Turret analog angle", turret.getAnalogPosition());

            telemetry.addLine();
        }

        follower.update();
        telemetry.update();
    }
}

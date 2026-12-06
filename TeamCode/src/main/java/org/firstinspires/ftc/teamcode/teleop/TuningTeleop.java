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
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.tools.Storage;

@Configurable
@TeleOp(name="Tuning Teleop")
public class TuningTeleop extends OpMode {
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Turret turret;
    private Vision vision;



    public static boolean testingFollower = true;
    public static boolean testingIntake = false;
        public static double intakePower = 0.0;
        public static boolean useFlowerIntake = false;
    public static boolean testingTransfer = false;
        public static double transferPower = 0.0;
    public static boolean testingTurret = false;
    public static boolean testingVision = false;



    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap);
        vision = new Vision(hardwareMap);
        telemetry.addLine("This OpMode requires Panels to work correctly. If you don't have it started, do that first");
        telemetry.update();
    }

    public void start() {
        if (Storage.turretStartHeading == -999) {
            turret.resetStartHeading();
        } else {
            turret.setStartHeading(Storage.turretStartHeading);
        }
    }

    public void loop() {
        if (testingFollower) {
            double forward = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double rotate = -gamepad1.right_stick_x;

            ManualDrive.driveOrHold(follower, forward, strafe, rotate);
            follower.update();

            telemetry.addLine("You can drive the robot with gamepad1");
            telemetry.addData("Robot Position", follower.pose());
            telemetry.addData("Robot Velocity", follower.velocity());
            telemetry.addLine();
        }

        if (testingIntake) {
            double power = gamepad2.right_stick_y;

            telemetry.addLine("You can control intake power with gamepad2 l-stick y");
            telemetry.addData("Intake power", power);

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


    }
}

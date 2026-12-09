package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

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

import java.util.List;

@TeleOp(name="Comp Teleop v2")
public class CompTeleop2 extends OpMode {
    private Follower follower;
    private Intake intake;
    private Lights lights;
    private Transfer transfer;
    private Turret turret;
    private Shooter shooter;
    private Vision vision;

    private List<LynxModule> allHubs;

    private boolean transferForward = false;
    private int shooterValue = 1;
    private double lastRuntime = 0;
    boolean rumbling = false;
    boolean rezeroing = false;


    public void init() {
        allHubs = hardwareMap.getAll(LynxModule.class);
        // Enable manual bulk caching
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        // This makes it so that sensors are saved once at the start of the loop instead of pulling in the middle of one

        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        lights = new Lights(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap, true);
        shooter = new Shooter(hardwareMap);
        vision = new Vision(hardwareMap);

        telemetry.setMsTransmissionInterval(100);
        telemetry.addData("Robot Pose", follower.pose());
        telemetry.update();
    }

    public void start() {
        resetRuntime();
    }

    public void loop() {
        double startTime = System.nanoTime();
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        follower.update();

        // CALCULATED VALUES HERE
        lastRuntime = getRuntime();

        Pose robotPose = follower.pose();
        Pose targetPose = DriveTools.chooseTarget(robotPose);

        double distance = MathTools.calculateDistance(follower.pose(), targetPose);
        double visionError = vision.findErrorForAutoLocking(Storage.color, DriveTools.isFar(robotPose));
        int launchSpeedTPS = (int) Math.round(MathTools.calculateNeededTPS(distance));
        double turretTurnPower = 0;


        // GAMEPAD TO VARIABLES HERE
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        double intakePower = gamepad2.left_stick_y;
        boolean intakeFlowerDown = gamepad2.left_trigger_pressed;
        boolean turretDebug = gamepad2.dpad_right;
        boolean transferOpen = gamepad2.right_trigger_pressed;
        boolean slowMode = gamepad1.right_trigger_pressed;



        // BUTTON PRESSES HERE
        if (gamepad1.bWasPressed()) {follower.setPose(PoseLibrary.gardenCorner);}
        if (gamepad2.xWasPressed()) {transferForward = !transferForward;}
        if (gamepad2.aWasPressed()) {shooterValue = -1;}
        if (gamepad2.bWasPressed()) {shooterValue = 0;}
        if (gamepad2.yWasPressed()) {shooterValue = 1;}


        // FOLLOWER CODE HERE

        if (slowMode) {
            forward *= .42;
            strafe *= .42;
            rotate *= .42;
        }

        ManualDrive.driveOrHold(follower, forward, strafe, rotate);

        // INTAKE CODE HERE
        intake.setPower(intakePower);
        if (intakeFlowerDown) {intake.flowerIntakeDown();}
        else {intake.flowerIntakeUp();}

        // TRANSFER CODE HERE
        if (transferForward) {transfer.setPower(1.0);}
        else {transfer.setPower(-1.0);}

        if (transferOpen) {transfer.openTransfer();}
        else {transfer.closeTransfer();}


        // SHOOTER CODE HERE
        if (shooterValue == -1) {shooter.setTPS(-600);}
        else if (shooterValue == 1) {shooter.setTPS(launchSpeedTPS);}
        else {shooter.stop();}

        // TURRET CODE HERE
        if (turretDebug) {
            if (rezeroing) {
                double rezeroValue = turret.findZero();
                if (!Double.isNaN(rezeroValue)) {
                    rezeroing = false;
                    turret.setStartHeading(rezeroValue);
                }
            } else {
                turret.autoAim(robotPose.heading(), robotPose.heading());
            }
        } else {
            if (!Double.isNaN(visionError)) {
                turretTurnPower = turret.autoAimLL(visionError);
            } else {
                turretTurnPower = turret.autoAim(Math.toDegrees(follower.pose().heading()), Math.toDegrees(targetPose.heading()));
            }
        }

        // FEEDBACK HERE
        if (shooter.atSpeed() && !rumbling) {
            rumbling = true;
            gamepad2.rumble(Gamepad.RUMBLE_DURATION_CONTINUOUS);
        } else if (!shooter.atSpeed() && rumbling) {
            rumbling = false;
            gamepad2.stopRumble();
        }

        // Lights would also go here but we don't have any right now


        // TELEMETRY
        telemetry.addData("Runtime", getRuntime());
        telemetry.addData("Delta Time", System.nanoTime() - startTime);
        telemetry.addData("Current Position", follower.pose());
        telemetry.addLine();
        telemetry.addData("Drive Controls (Forward, Strafe, Rotate)", new Pose(forward, strafe, rotate));
        telemetry.addData("Intake Power", intakePower);
        telemetry.addData("Transfer Power", transfer.getPower());
        telemetry.addLine();
        telemetry.addData("Target Pose", targetPose);
        telemetry.addData("Distance To Goal", distance);
        telemetry.addData("Target shooter speed", launchSpeedTPS);
        telemetry.addData("Actual shooter speed", shooter.getSpeed());
        telemetry.addData("Vision Error", visionError);
        telemetry.addData("Turret Turn Power", turretTurnPower);
        telemetry.addLine();

        telemetry.update();
    }
}

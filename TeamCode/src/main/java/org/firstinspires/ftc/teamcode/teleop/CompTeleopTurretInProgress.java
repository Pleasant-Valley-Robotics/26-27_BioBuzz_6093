package org.firstinspires.ftc.teamcode.teleop;

//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.tools.DriveTools;
import org.firstinspires.ftc.teamcode.tools.MathTools;
import org.firstinspires.ftc.teamcode.tools.PoseLibrary;
import org.firstinspires.ftc.teamcode.utils.HzCounter;

import java.util.List;

//@Config
@TeleOp(name="Comp Teleop v. Turret (with telemetry)")
public class CompTeleopTurretInProgress extends OpMode {
    //private FtcDashboard dashboard = FtcDashboard.getInstance();

    private ElapsedTime voltageTimer;
    private VoltageSensor voltageSensor;
    private List<LynxModule> allHubs;
    private HzCounter hzCounter;

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Turret turret;
    private Shooter shooter;

    private double voltage = 13.0;
    private int shooterValue = 0;
    boolean rumbling = false;
    boolean autoLocking = false;

    boolean rezeroing = false;
    public static int shotSpeed = 1300;



    public void init() {
        resetRuntime();
        voltageTimer = new ElapsedTime();
        allHubs = hardwareMap.getAll(LynxModule.class);
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        hzCounter = new HzCounter();

        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap, true);

        // Enable manual bulk caching
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        // This makes it so that sensors are saved once at the start of the loop instead of pulling in the middle of one
    }

    public void init_loop() {
        hzCounter.update();
        telemetry.addData("Min hz", hzCounter.min());
        telemetry.addData("Max hz", hzCounter.max());
        telemetry.addData("Mean hz", hzCounter.mean());
        telemetry.addData("Robot Pose", follower.pose());
        telemetry.update();
    }

    public void loop() {
        //telemetry = dashboard.getTelemetry();
        shooter.updatePIDFController();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        if (voltageTimer.milliseconds() > 250) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        follower.update();
        shooter.updatePIDFController();
        // CALCULATED VALUES HERE
        Pose robotPose = follower.pose();
        Pose targetPose = DriveTools.chooseTarget(robotPose);

        double distance = MathTools.calculateDistance(follower.pose(), targetPose);
        double turretTurnPower = 0;


        // GAMEPAD TO VARIABLES HERE
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        boolean slowMode = gamepad1.left_trigger_pressed;
        double intakePower = gamepad2.left_stick_y;
        boolean intakeFlowerDown = gamepad2.left_trigger_pressed;
        boolean turretDebug = gamepad2.dpad_right;
        boolean transferOpen = gamepad2.right_trigger_pressed;



        // BUTTON PRESSES HERE
        if (gamepad1.bWasPressed()) {follower.setPose(PoseLibrary.gardenCorner);}
        if (gamepad1.xWasPressed()) {autoLocking = !autoLocking;}
        if (gamepad2.aWasPressed()) {shooterValue = 0;}
        if (gamepad2.leftBumperWasPressed()) {shooterValue = -1;}
        if (gamepad2.yWasPressed()) {shooterValue = 1;}


        // FOLLOWER CODE HERE

        if (slowMode) {
            forward *= .35;
            strafe *= .35;
            rotate *= .35;
        }

        if (autoLocking) {
            rotate = DriveTools.autoLockChassis(robotPose.heading(), DriveTools.findAutoLockingAngle(robotPose));
        }

        ManualDrive.driveOrHold(follower, forward, strafe, rotate);

        // INTAKE CODE HERE
        intake.setPower(intakePower);
        if (intakeFlowerDown) {intake.flowerIntakeDown();}
        else {intake.flowerIntakeUp();}

        // TURRET CODE HERE
        /*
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
            double aimHeading = 0;
            if (turret.getQuadPosition() > 270) {

            } else if (turret.getQuadPosition() < 0) {

            } else {

            }

            if (turret.getQuadPosition() > 270 || turret.getQuadPosition() < 0) {
                outOfBounds = true;
            } else {
                if (outOfBounds) {

                } else {
                    turretTurnPower = turret.autoAim(Math.toDegrees(follower.pose().heading()), Math.toDegrees(targetPose.heading()));
                }
            }
        }

         */

        // SHOOTER CODE HERE
        if (shooterValue == -1) {shooter.setVelocity(-600, voltage);}
        else if (shooterValue == 1) {shooter.setVelocity(shotSpeed, voltage);}
        else {shooter.stop();}

        // TRANSFER CODE HERE
        if (transferOpen) {
            transfer.openTransfer();
        } else {
            transfer.closeTransfer();
        }

        // FEEDBACK HERE
        if (shooter.atSpeed() && !rumbling) {
            rumbling = true;
            gamepad2.rumble(300);
        } else if (!shooter.atSpeed() && rumbling) {
            rumbling = false;
            gamepad2.stopRumble();
        }

        // Lights would also go here but we don't have any right now

        // TELEMETRY
        hzCounter.update();
        telemetry.addData("Runtime", getRuntime());
        telemetry.addData("Min hz", hzCounter.min());
        telemetry.addData("Max hz", hzCounter.max());
        telemetry.addData("Mean hz", hzCounter.mean());
        telemetry.addData("Current Position", follower.pose());
        telemetry.addLine();
        telemetry.addData("Drive Controls (Forward, Strafe, Rotate)", new Pose(forward, strafe, rotate));
        telemetry.addData("Auto locking active?", autoLocking);
        telemetry.addData("Intake Power", intakePower);
        telemetry.addLine();
        telemetry.addData("Target Pose", targetPose);
        telemetry.addData("Distance To Goal", distance);
        telemetry.addData("Target shooter speed", shotSpeed);
        telemetry.addData("Actual shooter speed", shooter.getTPS());
        telemetry.addData("Turret Turn Power", turretTurnPower);
        telemetry.addLine();

        telemetry.update();
    }
}
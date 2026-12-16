package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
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
import org.firstinspires.ftc.teamcode.tools.DriveTools;
import org.firstinspires.ftc.teamcode.tools.MathTools;
import org.firstinspires.ftc.teamcode.tools.PoseLibrary;
import org.firstinspires.ftc.teamcode.utils.HzCounter;

import java.util.List;

@Configurable
@TeleOp(name="Comp Teleop v2 (with telemetry)")
public class CompTeleop2 extends OpMode {
    PanelsTelemetry pt = new PanelsTelemetry();

    private ElapsedTime voltageTimer;
    private VoltageSensor voltageSensor;
    private List<LynxModule> allHubs;
    private HzCounter hzCounter;

    private Follower follower;
    private Intake intake;
    private Shooter shooter;

    private double voltage = 13.0;
    private boolean shooterOn = false;
    boolean rumbling = false;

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

        // Enable manual bulk caching
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        // This makes it so that sensors are saved once at the start of the loop instead of pulling in the middle of one


        telemetry.setMsTransmissionInterval(100);
    }

    public void init_loop() {
        hzCounter.update();
        follower.update();
        telemetry.addData("Min hz", hzCounter.min());
        telemetry.addData("Max hz", hzCounter.max());
        telemetry.addData("Mean hz", hzCounter.mean());
        telemetry.addData("Robot Pose", follower.pose());
        telemetry.update();
    }

    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        if (voltageTimer.milliseconds() > 250) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        follower.update();

        // CALCULATED VALUES HERE
        Pose robotPose = follower.pose();
        Pose targetPose = DriveTools.chooseTarget(robotPose);

        double distance = MathTools.calculateDistance(follower.pose(), targetPose);
        int launchSpeedTPS = (int) Math.round(MathTools.interpolateNeededTPS(distance));


        // GAMEPAD TO VARIABLES HERE
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        boolean slowMode = gamepad1.right_trigger_pressed;
        double intakePower = gamepad2.left_stick_y;



        // BUTTON PRESSES HERE
        if (gamepad1.bWasPressed()) {follower.setPose(PoseLibrary.gardenCorner);}
        if (gamepad2.aWasPressed()) {shooterOn = true;}
        if (gamepad2.bWasPressed()) {shooterOn = false;}


        // FOLLOWER CODE HERE

        if (slowMode) {
            forward *= .42;
            strafe *= .42;
            rotate *= .42;
        }

        ManualDrive.driveOrHold(follower, forward, strafe, rotate);

        // INTAKE CODE HERE
        intake.setPower(intakePower);


        // SHOOTER CODE HERE
        shooter.updatePIDFController();
        if (shooterOn) {shooter.setVelocity(shotSpeed, voltage);}
        else {shooter.stop();}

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
        telemetry.addData("Voltage", voltage);
        telemetry.addData("Min hz", hzCounter.min());
        telemetry.addData("Max hz", hzCounter.max());
        telemetry.addData("Mean hz", hzCounter.mean());
        telemetry.addData("Current Position", follower.pose());
        telemetry.addLine();
        telemetry.addData("Drive Controls (Forward, Strafe, Rotate)", new Pose(forward, strafe, rotate));
        telemetry.addData("Intake Power", intakePower);
        telemetry.addLine();
        telemetry.addData("Target Pose", targetPose);
        telemetry.addData("Distance To Goal", distance);
        telemetry.addData("Target shooter speed", shotSpeed);
        telemetry.addData("Actual shooter speed", shooter.getTPS());
        telemetry.addLine();

        telemetry.update();
    }
}
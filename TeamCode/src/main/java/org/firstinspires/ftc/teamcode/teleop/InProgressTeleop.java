package org.firstinspires.ftc.teamcode.teleop;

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
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.tools.PoseLibrary;
import org.firstinspires.ftc.teamcode.utils.HzCounter;

import java.util.List;

@TeleOp(name="In Progress Teleop")
public class InProgressTeleop extends OpMode {
    private ElapsedTime voltageTimer; // I should just add a voltage manager at this point
    private VoltageSensor voltageSensor;
    private List<LynxModule> allHubs;
    private HzCounter hzCounter;

    private Follower follower;
    private Intake intake;
    private Transfer transfer;

    private double voltage = 13.0;
    private boolean transferForward = false;

    public void init() {
        resetRuntime();

        voltageTimer = new ElapsedTime();
        allHubs = hardwareMap.getAll(LynxModule.class);
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        hzCounter = new HzCounter();

        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);

        // Enable manual bulk caching
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        // This makes it so that sensors are saved once at the start of the loop instead of pulling in the middle of one

        telemetry.setMsTransmissionInterval(100);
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
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        if (voltageTimer.milliseconds() > 250) {
            voltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        follower.update();

        // GAMEPAD TO VARIABLES HERE
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        boolean slowMode = gamepad1.right_trigger_pressed;
        double intakePower = gamepad2.left_stick_y;
        boolean intakeFlowerDown = gamepad2.left_trigger_pressed;
        boolean transferOpen = gamepad2.right_trigger_pressed;

        // BUTTON PRESSES HERE
        if (gamepad1.bWasPressed()) {follower.setPose(PoseLibrary.gardenCorner);}
        if (gamepad2.xWasPressed()) {transferForward = !transferForward;}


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


        // TELEMETRY
        telemetry.addData("Runtime", getRuntime());
        telemetry.addData("Current Position", follower.pose());
        telemetry.addLine();
        telemetry.addData("Drive Controls (Forward, Strafe, Rotate)", new Pose(forward, strafe, rotate));
        telemetry.addData("Intake Power", intakePower);
        telemetry.addData("Transfer Power", transfer.getPower());
        telemetry.addLine();

        telemetry.update();
    }

}

package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.tools.Storage;
import org.firstinspires.ftc.teamcode.utils.HzCounter;

@Autonomous(name = "Auto - 16 Shot", group = "Autonomous")
public class Shoot16 extends LinearOpMode {
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Turret turret;
    private Shooter shooter;

    private VoltageSensor voltageSensor;
    private double voltage = 13.0;

    // TODO: Find ALL positions
    private Pose start = new Pose(0, 0, Math.toRadians(0));
    private Pose park = (Storage.parkClose) ? new Pose(16.59, 88.1, Math.toRadians(0)) : new Pose(16.59, 123.8, Math.toRadians(0));;

    public Command autoRoutine() {
        return parallel();
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap, false);
        shooter = new Shooter(hardwareMap);

        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        waitForStart();

        schedule(autoRoutine())
    }
}

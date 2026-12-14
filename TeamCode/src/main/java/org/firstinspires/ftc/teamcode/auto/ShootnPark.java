package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.tools.Storage;

@Autonomous(name = "ShootnPark", group = "Autonomous")
public class ShootnPark extends LinearOpMode {

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Vision vision;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(32.0379, 132.7679, 90);
    private final Pose path1 = poseFactory.of(32.0528, 123.4386, 130);
    private final Pose point2Start = poseFactory.of(32.0528, 123.4386, 130);
    private final Pose point2 = poseFactory.of(12.5738, 122.074, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
               follow(follower, path1()),
                deadline(waitMs(20000),
                        sequential(
                            waitUntil(
                                this::hiveUp
                            ),
                            shooter.setVelocityC(1300),
                            waitMs(900),
                            intake.setPowerC(1.0),
                            shooter.shootAllC(1300, 5000),
                            intake.setPowerC(0.0))),
                follow(follower, path2()
        ));
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        vision = new Vision(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
    private boolean hiveUp() {
        // If our error is anything other than non-existent, our hive should be up
        return !(vision.findErrorForAutoLocking(Storage.color, (follower.pose().y() > 70.75)) == -999999);
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }
}

package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.tools.AutoTools;
import org.firstinspires.ftc.teamcode.tools.PoseLibrary;
import org.firstinspires.ftc.teamcode.tools.Storage;
import org.firstinspires.ftc.teamcode.utils.HzCounter;

@Autonomous(name="Corner Park Only")
public class CornerParkOnly extends LinearOpMode {
    private HzCounter hzCounter;

    private Follower follower;
    private Turret turret;

    private final Pose park = (Storage.parkClose) ? PoseLibrary.closePark : PoseLibrary.farPark;

    public Command autoRoutine() {
        return sequential(
            deadline(
                waitMs(28000),
                sequential(
                    lazy(() -> waitMs(Storage.MSWait)),
                    lazy(() -> follow(follower, AutoTools.buildPathLinearLine(follower.pose(), park)))
                )
            ),
            lazy(() -> follow(follower, AutoTools.buildPathLinearLine(follower.pose(), park)))
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(PoseLibrary.farCorner);

        hzCounter = new HzCounter();
        Storage.turretStartHeading = 0;
        turret = new Turret(hardwareMap);

        while (opModeInInit()) {
            hzCounter.update();
            follower.update();

            telemetry.addLine("This auto assumes turret was started straight forward (aligned with front)");
            telemetry.addLine("You better have set it up correctly.");

            telemetry.addData("Robot Position", follower.pose());
            telemetry.addData("Hz", hzCounter.mean());

            telemetry.update();
        }

        waitForStart();
        Scheduler.schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            hzCounter.update();

            Scheduler.execute();

            telemetry.addData("Robot Position", follower.pose());
            telemetry.addData("Hz", hzCounter.mean());

            telemetry.update();

            Storage.turretStartHeading = turret.getQuadPosition();
        }


    }
}

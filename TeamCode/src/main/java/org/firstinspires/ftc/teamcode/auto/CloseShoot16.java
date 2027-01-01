package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.tools.AutoTools;
import org.firstinspires.ftc.teamcode.tools.DriveTools;
import org.firstinspires.ftc.teamcode.tools.MathTools;
import org.firstinspires.ftc.teamcode.tools.PoseLibrary;
import org.firstinspires.ftc.teamcode.tools.Storage;
import org.firstinspires.ftc.teamcode.utils.HzCounter;

@Autonomous(name="Close Shoot 16")
public class CloseShoot16 extends LinearOpMode {
    private HzCounter hzCounter;

    private Follower follower;
    private Turret turret;
    private Shooter shooter;
    private Transfer transfer;
    private Intake intake;

    private final Pose park = (Storage.parkClose) ? PoseLibrary.closePark : PoseLibrary.farPark;

    public Command autoRoutine() {
        return sequential(
                deadline(
                        waitMs(26500),
                        sequential(
                                race(
                                        Groups.loop(lazy(() -> instant(() -> shooter.setVelocity(1300, 13.0)))),
                                        sequential(
                                                lazy(() -> waitMs(Storage.MSWait)),
                                                lazy(() -> instant(() -> intake.setPower(1.0))),

                                                lazy(() -> instant(() -> transfer.openTransfer())),
                                                lazy(() -> waitMs(2500)),
                                                lazy(() -> instant(() -> transfer.closeTransfer())),

                                                deadline(
                                                    waitMs(3000),
                                                    lazy(() -> instant(() -> follow(follower, Paths.line(follower.pose(), PoseLibrary.gardenCorner))))
                                                )


                                        )
                                ),
                                lazy(() -> instant(() -> shooter.stop())),
                                lazy(() -> instant(() -> transfer.closeTransfer())),
                                lazy(() -> instant(() -> intake.stop())),

                                lazy(() -> follow(follower, Paths.curve(follower.pose(), PoseLibrary.fromCloseToParkControl, park)))
                        )

                ),
                lazy(() -> follow(follower, Paths.curve(follower.pose(), PoseLibrary.fromCloseToParkControl, park)))
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(PoseLibrary.closeStart);

        hzCounter = new HzCounter();
        Storage.turretStartHeading = 270;
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        transfer = new Transfer(hardwareMap);
        intake = new Intake(hardwareMap);

        while (opModeInInit()) {
            hzCounter.update();
            follower.update();

            telemetry.addLine("This auto assumes turret was started at 270 (90 degrees CLOCKWISE from the front)");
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
            Pose roboPose = follower.pose();
            turret.setServoPowers(turret.findAutoAimPower(roboPose.heading(), MathTools.findHeading(roboPose, DriveTools.chooseTarget(roboPose))));

            Scheduler.execute();

            telemetry.addData("Robot Position", roboPose);
            telemetry.addData("Hz", hzCounter.mean());

            telemetry.update();

            Storage.turretStartHeading = turret.getQuadPosition();
        }


    }
}

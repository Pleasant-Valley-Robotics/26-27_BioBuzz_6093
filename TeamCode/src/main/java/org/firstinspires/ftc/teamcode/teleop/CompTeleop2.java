package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;
import org.firstinspires.ftc.teamcode.tools.Storage;

@TeleOp(name="Comp Teleop v2")
public class CompTeleop2 extends OpMode {
    private Follower follower;
    private Intake intake;
    private Lights lights;
    private Transfer transfer;
    private Turret turret;
    private Vision vision;

    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        lights = new Lights(hardwareMap);
        transfer = new Transfer(hardwareMap);
        turret = new Turret(hardwareMap);
        vision = new Vision(hardwareMap);
    }

    public void start() {
        if (Storage.turretStartHeading == -999) {
            turret.resetStartHeading();
        } else {
            turret.setStartHeading(Storage.turretStartHeading);
        }
    }

    public void loop() {


        follower.update();
        telemetry.update();
    }
}

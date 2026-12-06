package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.Vision;

@TeleOp(name="Tuning Teleop")
public class TuningTeleop extends OpMode {
    private Follower follower;
    private Vision vision;
    private Turret turret;
    private Intake intake;



    public void init() {
        follower = Constants.create(hardwareMap);
        vision = new Vision(hardwareMap);
        turret = new Turret(hardwareMap);
        intake = new Intake(hardwareMap);
    }

    public void loop() {

    }
}

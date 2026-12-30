package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.Turret;
@Autonomous(name="Magnet Test")
public class MagnetTest extends OpMode {
    private Turret turret;

    public void init() {
        turret = new Turret(hardwareMap, false);
        turret.correctPositionForAuto(false);
    }

    public void loop() {

    }
}

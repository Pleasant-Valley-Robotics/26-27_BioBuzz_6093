package org.firstinspires.ftc.teamcode.tools;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Autonomous(name="Auto settings v2")
public class AutoSettings2 extends LinearOpMode {
    // This is a linear opmode, which has a different format than the standard opMode.
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        while (opModeInInit()) { // While we are in init, you can change the settings
            // I feel like the rest of this is pretty self explanatory
            if (gamepad1.xWasPressed()) {
                Storage.color = (Storage.color == 1) ? -1 : 1;}
            if (gamepad1.aWasPressed()) {Storage.close = !Storage.close;}
            if (gamepad1.yWasPressed()) {Storage.parkClose = !Storage.parkClose;}
            if (gamepad1.dpadUpWasPressed()) {Storage.MSWaitForTip += 1000;}
            if (gamepad1.dpadDownWasPressed()) {Storage.MSWaitForTip -= 1000;}



            telemetry.addLine("Color is currently " + (Storage.color == 1 ?
                    "<font color='blue'><b>blue</b></font>" : "<font color='red'><b>red</b></font>") + ".");
            telemetry.addLine("         <font color='black'>Press x to toggle</font>");
            telemetry.addLine();

            telemetry.addLine("Set auto is currently " + (Storage.close ?
                    "<font color='green'><b>on garden side</b></font>" : "<font color='red'><b>not garden side</b></font>") + ".");
            telemetry.addLine("         <font color='black'>Press a to toggle</font>");
            telemetry.addLine();

            telemetry.addLine("Set park is currently " + (Storage.parkClose ?
                    "<font color='green'><b>on garden side</b></font>" : "<font color='red'><b>not garden side</b></font>") + ".");
            telemetry.addLine("         <font color='black'>Press y to toggle</font>");
            telemetry.addLine();

            telemetry.addLine("Wait is currently <font color='black'><b>" + Storage.MSWaitForTip + " milliseconds</b></font>" + ".");
            telemetry.addLine("         <font color='black'>Control with dPad</font>");

            telemetry.update();
        }
    }
}

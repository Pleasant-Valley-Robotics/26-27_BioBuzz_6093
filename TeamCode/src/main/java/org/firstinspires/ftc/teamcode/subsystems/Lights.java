package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Lights {
    private final Servo ledBrick;

    private enum LedBrickColors {
        RED(0.300),
        ORANGE(0.333),
        YELLOW(0.388),
        SAGE(0.444),
        GREEN(0.500),
        AZURE(0.555),
        BLUE(0.611),
        INDIGO(0.666),
        VIOLET(0.722);



        private final double value;


        LedBrickColors(double value) {
            this.value = value;
        }

        public double getValue() {
            return value;
        }
    };


    public Lights(HardwareMap h) {
        ledBrick = h.get(Servo.class, "light");
    }

    public void autoSetLights(int targetSpeed, int currentSpeed) {
        int tolerance = 35;
        if (targetSpeed == 0) { // If powered off, turn off led
            ledBrick.setPosition(0);
        } else if (targetSpeed < 0) {
            ledBrick.setPosition(LedBrickColors.VIOLET.getValue()); // If reverse motor, set violet
        } else {
            if (Math.abs(currentSpeed - targetSpeed) < tolerance) { // If we are within tolerance of our target, set blue
                ledBrick.setPosition(LedBrickColors.BLUE.getValue());
            } else { // Otherwise turn off led
                ledBrick.setPosition(0);
            }
        }
    }
}

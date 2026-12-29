package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.PriorityQueue;

public class HzCounter {
    private ElapsedTime timer;
    private double lastTime = -1;
    private double max = Double.NEGATIVE_INFINITY;
    private double min = Double.POSITIVE_INFINITY;
    private double sum = 0;
    private double count = 0;

    public HzCounter() {
        timer = new ElapsedTime();
    }

    public void update() {
        double newTime = timer.milliseconds();

        if (lastTime < 0) {
            lastTime = newTime;
            return;
        }
        double deltaTime = newTime - lastTime;

        double hz = 1000/deltaTime;
        max = Math.max(max, hz);
        min = Math.min(min, hz);
        sum += hz;
        count++;

        if (newTime >= 1000) {
            timer.reset();
            lastTime = 0;
            max=Double.NEGATIVE_INFINITY;
            min= Double.POSITIVE_INFINITY;
            sum=0;
            count=0;
        } else {
            lastTime = newTime;
        }

    }

    public double min() {
        return min;
    }

    public double max() {
        return max;
    }

    public double mean() {
        return sum / count;
    }


}

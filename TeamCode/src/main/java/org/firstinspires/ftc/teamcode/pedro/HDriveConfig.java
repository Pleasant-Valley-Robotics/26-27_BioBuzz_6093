package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.config.Validator.nonnegative;

import com.pedropathing.config.ConfigVar;
import com.pedropathing.config.Configuration;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class HDriveConfig {
    public final ConfigVar<String> motorName = ConfigVar.required();
    public final ConfigVar<DcMotorSimple.Direction> motorDirection = ConfigVar.required();
    /** Smallest power change that triggers a hardware write. */
    public final ConfigVar<Double> powerThreshold = ConfigVar.of(0.01, nonnegative());

    public HDriveConfig(Configuration<HDriveConfig> config) {
        config.configure(this);
    }
}

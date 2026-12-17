package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.util.Locale;

/** Builds the follower from the saved tune, or from Constants.java if there is no usable saved tune. */
public class TunedRobot {
    public static final double LOW_BATTERY = 12.0;

    /** null when there is no tune at all. */
    public final Follower follower;
    /** Says which tune is active and why. */
    public final String source;

    TunedRobot(Follower follower, String source) {
        this.follower = follower;
        this.source = source;
    }

    /** On the Control Hub this is /sdcard/FIRST/pedro-tune */
    public static File folder() {
        return new File(AppUtil.FIRST_FOLDER, "pedro-tune");
    }

    public static TunedRobot create(HardwareMap hardwareMap) {
        Tune.Loaded saved = Tune.load(folder(), RobotSetup.ROBOT_NAME);
        String reason = whyNotSaved(saved, RobotSetup.USE_SAVED_TUNE);
        if (reason == null) {
            Follower follower = new Follower(
                    new PinpointLocalizer(hardwareMap, saved.tune.pinpointConfig(true, true)),
                    new Mecanum(hardwareMap, saved.tune.mecanumConfig()),
                    new Foresight(saved.tune.foresightConfig()));
            return new TunedRobot(follower, "SAVED FILE for " + saved.tune.robot + ". " + saved.message);
        }
        Follower follower = Constants.create(hardwareMap);
        if (follower != null) return new TunedRobot(follower, "CONSTANTS.JAVA. " + reason);
        return new TunedRobot(null, "NONE. " + reason + " Constants.java has no tune either.");
    }

    /** null means the saved tune will be used. */
    static String whyNotSaved(Tune.Loaded saved, boolean useSavedTune) {
        if (!useSavedTune) return "USE_SAVED_TUNE is false in RobotSetup.java.";
        if (saved.status != Tune.Status.OK) return saved.message;
        if (!saved.tune.complete()) return "The saved tune is not finished.";
        return null;
    }

    public static double battery(HardwareMap hardwareMap) {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.getAll(VoltageSensor.class)) {
            double volts = sensor.getVoltage();
            if (volts > 0) lowest = Math.min(lowest, volts);
        }
        return lowest;
    }

    public static String batteryText(double volts) {
        if (Double.isInfinite(volts)) return "unknown";
        return String.format(Locale.US, "%.1f V", volts)
                + (volts < LOW_BATTERY ? "  LOW! Change it. A low battery gives a bad tune." : "");
    }
}

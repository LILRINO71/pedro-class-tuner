package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.network.DeviceNameManagerFactory;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.util.Locale;
import java.util.function.Consumer;
import java.util.function.Function;

public class TunedRobot {
    public static final double LOW_BATTERY = 12.0;

    // Only the tests change this.
    static Function<Consumer<String>, TunedRobot> testRobot = null;

    public final Follower follower;
    public final String source;

    TunedRobot(Follower follower, String source) {
        this.follower = follower;
        this.source = source;
    }

    public static File folder() {
        return new File(AppUtil.FIRST_FOLDER, "pedro-tune");
    }

    public static String robotName() {
        return DeviceNameManagerFactory.getInstance().getDeviceName();
    }

    public static TunedRobot create(HardwareMap hardwareMap, Consumer<String> screen) {
        if (testRobot != null) return testRobot.apply(screen);
        Tune.Loaded saved = Tune.load(folder(), robotName());
        String reason = whyNotSaved(saved, RobotSetup.USE_SAVED_TUNE);
        if (reason == null) {
            Follower follower = new SafeFollower(
                    new PinpointLocalizer(hardwareMap, saved.tune.pinpointConfig(saved.tune.get("pinpointName"), true, true)),
                    new Mecanum(hardwareMap, saved.tune.mecanumConfig()),
                    new Foresight(saved.tune.foresightConfig()), screen);
            return new TunedRobot(follower, "SAVED ON THIS ROBOT (" + saved.tune.robot + "). " + saved.message);
        }
        Follower plain = Constants.create(hardwareMap);
        if (plain == null) return new TunedRobot(null, "NONE. " + reason);
        return new TunedRobot(new SafeFollower(plain.localizer, plain.drivetrain, plain.algorithm(), screen),
                "pedro/Constants.java. " + reason);
    }

    public static Follower forPastedCode(HardwareMap hardwareMap) {
        Telemetry telemetry = testRobot == null ? runningTelemetry() : null;
        Consumer<String> screen = text -> {
            if (telemetry == null) return;
            telemetry.log().add(text);
            telemetry.update();
        };
        TunedRobot robot = create(hardwareMap, screen);
        if (robot.follower == null) {
            throw new IllegalStateException("NO TUNE YET. Run the \"Pedro Tuner\" TeleOp first. " + robot.source);
        }
        screen.accept("Tune: " + robot.source);
        screen.accept("Battery: " + batteryText(battery(hardwareMap)));
        return robot.follower;
    }

    private static Telemetry runningTelemetry() {
        try {
            OpMode opMode = OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getActivity()).getActiveOpMode();
            return opMode.telemetry;
        } catch (RuntimeException e) {
            RobotLog.ee("PedroClass", e, "no screen for the messages");
            return null;
        }
    }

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
        return String.format(Locale.US, "%.1f V", volts) + (volts < LOW_BATTERY ? "  LOW! Change it." : "");
    }
}

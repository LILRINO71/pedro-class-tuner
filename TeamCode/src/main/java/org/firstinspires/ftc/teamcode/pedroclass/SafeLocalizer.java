package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.function.Supplier;

// When a read fails, the FTC SDK gives back zeros instead of an error. To Pedro that looks like a robot that
// jumped to 0, 0 and stopped. This keeps the last good position for a short dropout and stops for a long one.
public class SafeLocalizer implements Localizer {
    static final double MAX_SECONDS = 0.3;
    private static final int MIN_BAD_READS = 3;

    private final Localizer real;
    private final Supplier<String> readProblem;
    private final ElapsedTime sinceFirstBadRead = new ElapsedTime();
    private MotionState state;
    private int badReads;

    // readProblem says what was wrong with the newest read, or null if it was good.
    public SafeLocalizer(Localizer real, Supplier<String> readProblem) {
        this.real = real;
        this.readProblem = readProblem;
        state = real.state();
    }

    public static Localizer pinpoint(HardwareMap hardwareMap, PinpointConfig config) {
        Localizer real = new PinpointLocalizer(hardwareMap, config);
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        return new SafeLocalizer(real, () -> {
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            return status == GoBildaPinpointDriver.DeviceStatus.READY ? null : status.toString();
        });
    }

    @Override
    public void update() {
        real.update();
        String problem = readProblem.get();
        if (problem == null) {
            if (badReads > 0) RobotLog.ww("PedroClass", "Pinpoint is back after " + badReads + " bad reads");
            badReads = 0;
            state = real.state();
            return;
        }
        if (badReads++ == 0) {
            sinceFirstBadRead.reset();
            RobotLog.ww("PedroClass", "Pinpoint bad read: " + problem);
        }
        if (badReads >= MIN_BAD_READS && sinceFirstBadRead.seconds() > MAX_SECONDS) {
            throw new IllegalStateException("The Pinpoint stopped answering (" + problem + "). Push in both ends of its"
                    + " I2C cable and both pod cables, and keep them away from the motor wires.");
        }
    }

    @Override
    public void setPose(Pose pose) {
        real.setPose(pose);
        state = state.withPose(pose);
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void reset() {
        real.reset();
    }
}

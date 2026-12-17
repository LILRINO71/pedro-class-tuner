package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroclass.Step;
import org.firstinspires.ftc.teamcode.pedroclass.Tune;

import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;

// Runs the official steps in ForesightTuner.java and AutoOffsets.java, without the web page.
// The order and limits copy ForesightTuner.run() in Pedro-Pathing/Quickstart, commit d06a187.
public final class OfficialSteps {
    private static final double DECELERATION_VELOCITY = 30;
    // The official step uses full power. A fast robot then needs more than the 24 in it is allowed to stop in.
    private static final double FORWARD_BRAKING_POWER = 0.65;

    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;
    private final Function<HardwareMap, Localizer> localizer;
    private final Function<HardwareMap, Drivetrain> drivetrain;

    public OfficialSteps(HardwareMap hardwareMap, Telemetry telemetry,
                         Function<HardwareMap, Localizer> localizer, Function<HardwareMap, Drivetrain> drivetrain) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        this.localizer = localizer;
        this.drivetrain = drivetrain;
    }

    public Map<String, String> run(Step step, Tune tune, double distance) throws InterruptedException {
        switch (step) {
            case OFFSETS: {
                Vector2D center = ready(new AutoOffsets(localizer, drivetrain) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode();
                return results(step, Arrays.asList(-center.y(), -center.x()));
            }
            case HEADING_BRAKING:
                return results(step, ready(new HeadingBraking(localizer, drivetrain) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode());
            case HEADING_KP:
                return results(step, Arrays.asList(ready(new HeadingTuner(localizer, drivetrain) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode()));
            case FORWARD_VELOCITY:
                return results(step, Arrays.asList(ready(new ForwardVelocity(localizer, drivetrain, distance) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode()));
            case FORWARD_DECELERATION:
                return results(step, Arrays.asList(ready(new ForwardDeceleration(localizer, drivetrain,
                        Math.min(DECELERATION_VELOCITY, 0.8 * tune.number("forwardVelocity"))) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode()));
            case FORWARD_KP:
                return results(step, ready(new ForwardTranslational(localizer, drivetrain) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode());
            default:
        }

        double linear = tune.number("headingLinear");
        double quadratic = tune.number("headingQuadratic");
        double kP = tune.number("headingKP");
        switch (step) {
            case STRAFE_VELOCITY:
                return results(step, Arrays.asList(ready(new StrafeVelocity(localizer, drivetrain, linear, quadratic, kP, distance) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode()));
            case STRAFE_DECELERATION:
                return results(step, Arrays.asList(ready(new StrafeDeceleration(localizer, drivetrain, linear, quadratic, kP,
                        Math.min(DECELERATION_VELOCITY, 0.8 * tune.number("strafeVelocity"))) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode()));
            case FORWARD_BRAKING:
                ForwardBraking braking = new ForwardBraking(localizer, drivetrain, linear, quadratic, kP, Math.max(distance, 15)) {
                    @Override public void waitForStart() { }
                };
                braking.maxPower = FORWARD_BRAKING_POWER;
                return results(step, ready(braking).runTuningOpMode());
            case STRAFE_BRAKING:
                return results(step, ready(new StrafeBraking(localizer, drivetrain, linear, quadratic, kP, Math.max(distance, 15)) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode());
            case STRAFE_KP:
                return results(step, ready(new StrafeTranslational(localizer, drivetrain, linear, quadratic, kP) {
                    @Override public void waitForStart() { }
                }).runTuningOpMode());
            default:
                throw new IllegalArgumentException(step + " is not an official step.");
        }
    }

    // The kP step measures how fast the robot reacts to its motors (tau). With the motors braking, it needs
    // about speed * tau inches to stop. The kP step saves tau * alpha^2 / top speed, so this works backwards.
    public static Map<String, String> estimateBraking(Step step, Tune tune) {
        double tau;
        if (step == Step.FORWARD_BRAKING) {
            double alpha = ForwardTranslational.ALPHA_LARGE;
            tau = tune.number("forwardPrimary") / (alpha * alpha * tune.number("coast"));
        } else {
            double alpha = StrafeTranslational.ALPHA_LARGE;
            tau = tune.number("strafePrimary") * tune.number("strafeVelocity") / (alpha * alpha);
        }
        return results(step, Arrays.asList(tau, 0.0));
    }

    public static Map<String, String> offsetsByHand(Pose position) {
        Vector2D offset = AutoOffsets.turnOffset(position);
        return results(Step.OFFSETS, Arrays.asList(offset.y(), offset.x()));
    }

    public static void zeroPose(Localizer localizer) {
        PinpointTuner.zeroPose(localizer);
    }

    private <T extends TuningOpMode<?>> T ready(T step) {
        step.hardwareMap = hardwareMap;
        step.telemetry = telemetry;
        return step;
    }

    private static Map<String, String> results(Step step, List<Double> values) {
        if (values.size() < step.keys.length) throw new IllegalStateException("It stopped before it finished.");
        Map<String, String> results = new HashMap<>();
        for (int i = 0; i < step.keys.length; i++) results.put(step.keys[i], Double.toString(values.get(i)));
        return results;
    }
}

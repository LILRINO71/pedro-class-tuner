package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.procedures.OfficialSteps;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import static com.pedropathing.api.Paths.line;

// Nothing here needs changing.
@TeleOp(name = "Pedro Tuner", group = "Pedro class")
public class GuidedTuner extends LinearOpMode {
    private static final double SPIN_POWER = 0.3;
    private static final String[] WHEELS = {"FRONT LEFT", "FRONT RIGHT", "BACK LEFT", "BACK RIGHT"};

    private final int[] distances = new int[Step.values().length];
    private Tune tune;
    private Localizer stepLocalizer;
    private String lastResult = "";

    protected File folder() {
        return TunedRobot.folder();
    }

    protected String robotName() {
        return TunedRobot.robotName();
    }

    protected double battery() {
        return TunedRobot.battery(hardwareMap);
    }

    protected Collection<String> motorNames() {
        return hardwareMap.getAllNames(DcMotor.class);
    }

    protected Collection<String> pinpointNames() {
        return hardwareMap.getAllNames(GoBildaPinpointDriver.class);
    }

    protected Localizer makeLocalizer(boolean useDirections, boolean useOffsets) {
        return SafeLocalizer.pinpoint(hardwareMap, tune.pinpointConfig(pinpointName(), useDirections, useOffsets));
    }

    protected String pinpointStatus() {
        return String.valueOf(hardwareMap.get(GoBildaPinpointDriver.class, pinpointName()).getDeviceStatus());
    }

    private String pinpointName() {
        Collection<String> names = pinpointNames();
        if (names.size() == 1) return names.iterator().next();
        if (tune.done(Step.PODS) && names.contains(tune.get("pinpointName"))) return tune.get("pinpointName");
        throw new IllegalStateException(names.isEmpty()
                ? "The robot configuration has no goBILDA Pinpoint. Add it on the I2C port it is plugged into."
                : "The robot configuration has more than one Pinpoint: " + names + ". Keep only the real one.");
    }

    private Drivetrain makeDrivetrain() {
        return new Mecanum(hardwareMap, tune.mecanumConfig());
    }

    private void spinMotor(String name, double power) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setPower(power);
    }

    private void cutPower(boolean brake) {
        for (String name : motorNames()) {
            DcMotor motor = hardwareMap.get(DcMotor.class, name);
            if (tune.done(Step.MOTORS) && isWheel(name)) {
                motor.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
            }
            motor.setPower(0);
        }
    }

    private boolean isWheel(String name) {
        for (String wheel : WHEELS) if (tune.get(key(wheel) + "Name").equals(name)) return true;
        return false;
    }

    private static String key(String wheel) {
        switch (wheel) {
            case "FRONT LEFT":
                return "frontLeft";
            case "FRONT RIGHT":
                return "frontRight";
            case "BACK LEFT":
                return "backLeft";
            default:
                return "backRight";
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        for (Step step : Step.values()) distances[step.ordinal()] = step.defaultDistance();

        Tune.Loaded saved = Tune.load(folder(), robotName());
        telemetry.addLine("PEDRO TUNER for " + robotName());
        telemetry.addLine(saved.message);
        telemetry.addData("Battery", TunedRobot.batteryText(battery()));
        telemetry.addLine("Use gamepad 1. Press Play. It goes from step to step and counts down before it moves.");
        telemetry.addLine("B or Stop stops it at any time.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        try {
            tune = saved.status == Tune.Status.OK ? saved.tune : replacement(saved);
            if (tune == null) return;
            if (!tune.complete() || !tune.done(Step.LINE_TEST)) runFrom(firstUnfinished());
            menu();
        } catch (IOException e) {
            ask("COULD NOT SAVE: " + e.getMessage(), "Restart the robot and try again.", "Press Stop.");
        }
    }

    private Tune replacement(Tune.Loaded saved) throws IOException {
        if (saved.status == Tune.Status.OTHER_ROBOT) {
            char choice = ask(saved.message, "A = this is the same robot with a new name. Keep the tune.",
                    "X = it is another robot. Start a new tune (the old file is renamed old-tune.txt)", 'a', 'x');
            if (choice == 'a') {
                Tune renamed = saved.tune.renamed(robotName());
                renamed.save(folder());
                return renamed;
            }
        } else if (saved.status == Tune.Status.DAMAGED) {
            ask(saved.message, "To keep it, press Stop now.",
                    "X = start a new tune (the old file is renamed old-tune.txt)", 'x');
        }
        if (isStopRequested()) return null;
        if (saved.status != Tune.Status.NONE) Tune.setAside(folder());
        return new Tune(robotName());
    }

    private void menu() throws InterruptedException, IOException {
        Step[] steps = Step.values();
        int cursor = firstUnfinished().ordinal();
        drainButtons();
        while (!isStopRequested()) {
            telemetry.addLine("PEDRO TUNER for " + tune.robot);
            for (Step step : steps) {
                telemetry.addLine((step.ordinal() == cursor ? "> " : "   ") + (step.ordinal() + 1) + ". " + step.title
                        + (tune.done(step) ? "  DONE" : ""));
            }
            if (!tune.complete()) telemetry.addLine("Every finished step is saved.");
            else telemetry.addLine(RobotSetup.USE_SAVED_TUNE ? "TUNE COMPLETE. Every path in the app uses it."
                    : "TUNE COMPLETE, but USE_SAVED_TUNE is false, so paths use pedro/Constants.java.");
            telemetry.addData("Battery", TunedRobot.batteryText(battery()));
            telemetry.addLine("D-pad = move, A = run from here, X = show Java, Y = start over");
            telemetry.update();

            switch (button()) {
                case 'u':
                    cursor = (cursor + steps.length - 1) % steps.length;
                    break;
                case 'd':
                    cursor = (cursor + 1) % steps.length;
                    break;
                case 'a':
                    runFrom(steps[cursor]);
                    cursor = firstUnfinished().ordinal();
                    drainButtons();
                    break;
                case 'x':
                    showJava();
                    drainButtons();
                    break;
                case 'y':
                    if (ask("Start over? This clears every step.", "The old file is kept as old-tune.txt.",
                            "X = yes, B = no", 'x', 'b') == 'x') {
                        Tune.setAside(folder());
                        tune = new Tune(robotName());
                        cursor = 0;
                    }
                    break;
                default:
            }
        }
    }

    private Step firstUnfinished() {
        for (Step step : Step.values()) if (!tune.done(step)) return step;
        return Step.LINE_TEST;
    }

    private void runFrom(Step step) throws InterruptedException, IOException {
        Step missing = step.missing(tune);
        if (missing != null) {
            ask(step.title + " can't run yet.", "First finish step " + (missing.ordinal() + 1) + ": " + missing.title + ".",
                    "B = back", 'b');
            return;
        }
        lastResult = "";
        Step previous = null;
        while (!isStopRequested()) {
            char choice = previous != null && step.canFollow(previous, distances[previous.ordinal()], robotNow()) ? countdown(step, 5) : ' ';
            while (choice == ' ') {
                choice = intro(step);
                if (choice == 'b') return;
                if (choice == 'a') choice = countdown(step, 3);
            }

            String problem;
            try {
                stepLocalizer = null;
                Map<String, String> results = run(step, choice);
                cutPower(true);
                if (results == null || isStopRequested()) return;
                tune.finish(step, results);
                tune.save(folder());
                StringBuilder numbers = new StringBuilder(step.title
                        + (choice == 'x' && step != Step.OFFSETS ? ": ESTIMATE SAVED" : ": DONE AND SAVED"));
                for (String key : step.keys) numbers.append("\n   ").append(key).append(" = ").append(tune.get(key));
                lastResult = numbers.toString();
                RobotLog.ii("PedroClass", lastResult);
                if (tune.done(Step.LINE_TEST)) return;
                previous = step;
                step = firstUnfinished();
                continue;
            } catch (RuntimeException e) {
                if (isStopRequested()) return;
                problem = e.getMessage() == null ? e.toString() : e.getMessage();
                RobotLog.ee("PedroClass", e, step.title + " did not finish: " + problem);
            } finally {
                cutPower(true);
            }
            if (ask(step.title + " did not finish. Nothing from it was saved.", problem,
                    (problem.contains("past the test's ends") ? "It needed too much room to stop. Move it back to the start."
                            + " Then use D-pad left for a shorter distance" + (canEstimate(step) ? " or X to skip it" : "") + ".\n" : "")
                            + "A = try again, B = list", 'a', 'b') == 'b') return;
            lastResult = "";
            previous = null;
        }
    }

    private Pose robotNow() {
        if (stepLocalizer == null) return null;
        sleep(500);
        stepLocalizer.update();
        return stepLocalizer.pose();
    }

    // Gives 'a' to go, or ' ' if B was pressed.
    private char countdown(Step step, int seconds) {
        drainButtons();
        if (!step.movesByItself()) return 'a';
        ElapsedTime timer = new ElapsedTime();
        while (!isStopRequested()) {
            int left = seconds - (int) timer.seconds();
            if (left <= 0) return 'a';
            telemetry.addLine("STAND CLEAR. IT MOVES BY ITSELF IN " + left);
            telemetry.addLine("Step " + (step.ordinal() + 1) + ": " + step.title + ". " + step.where);
            telemetry.addLine("Clear floor: " + step.floor);
            telemetry.addLine("B = wait");
            if (!lastResult.isEmpty()) telemetry.addLine(lastResult);
            telemetry.update();
            if (button() == 'b') return ' ';
        }
        return ' ';
    }

    // The braking numbers can be worked out from the kP step, so a braking step can be skipped after it.
    private boolean canEstimate(Step step) {
        return step == Step.FORWARD_BRAKING && tune.done(Step.FORWARD_KP)
                || step == Step.STRAFE_BRAKING && tune.done(Step.STRAFE_KP) && tune.done(Step.STRAFE_VELOCITY);
    }

    private char intro(Step step) {
        int shortest = step.defaultDistance() / 2;
        drainButtons();
        while (!isStopRequested()) {
            if (!lastResult.isEmpty()) telemetry.addLine(lastResult);
            telemetry.addLine("STEP " + (step.ordinal() + 1) + " of " + Step.values().length + ": " + step.title);
            telemetry.addLine(step.where);
            telemetry.addLine("Clear floor: " + step.floor);
            if (step.hasDistance) {
                telemetry.addLine("Distance: " + distances[step.ordinal()]
                        + " in (D-pad left/right). Use the default unless the room is too small.");
            }
            if (tune.done(step)) {
                StringBuilder cleared = new StringBuilder();
                for (Step later : step.dependents()) {
                    if (tune.done(later)) cleared.append(" ").append(later.ordinal() + 1);
                }
                telemetry.addLine("Already done." + (cleared.length() == 0 ? ""
                        : " New numbers will clear steps" + cleared + "."));
            }
            telemetry.addData("Battery", TunedRobot.batteryText(battery()));
            telemetry.addLine("A = start, B = list" + (step == Step.OFFSETS ? ", X = turn it by hand instead" : "")
                    + (canEstimate(step) ? ", X = skip it and use an estimate" : ""));
            if (step.movesByItself()) telemetry.addLine("A starts a 3 second countdown. B or Stop stops the robot.");
            telemetry.update();

            char pressed = button();
            int i = step.ordinal();
            if (step.hasDistance && pressed == 'l') distances[i] = Math.max(shortest, distances[i] - 6);
            if (step.hasDistance && pressed == 'r') distances[i] = Math.min(72, distances[i] + 6);
            if (pressed == 'a' || pressed == 'b' || (pressed == 'x' && (step == Step.OFFSETS || canEstimate(step)))) return pressed;
        }
        return 'b';
    }

    private void showJava() {
        if (!tune.complete()) {
            ask("The Java code is ready when steps 1 to 14 are done.", "", "B = back", 'b');
            return;
        }
        String[] lines = tune.toJava().split("\n");
        int size = 16;
        int pages = (lines.length + size - 1) / size;
        int page = 0;
        drainButtons();
        while (!isStopRequested()) {
            telemetry.addLine("Constants.java, page " + (page + 1) + " of " + pages + " (D-pad left/right, B = back)");
            telemetry.addLine("The whole file is on the robot: " + new File(folder(), Tune.JAVA_FILE));
            for (int i = page * size; i < Math.min(lines.length, (page + 1) * size); i++) telemetry.addLine(lines[i]);
            telemetry.update();
            char pressed = button();
            if (pressed == 'l') page = Math.max(0, page - 1);
            if (pressed == 'r') page = Math.min(pages - 1, page + 1);
            if (pressed == 'b') return;
        }
    }

    private char ask(String title, String detail, String buttons, char... allowed) {
        drainButtons();
        while (!isStopRequested()) {
            telemetry.addLine(title);
            if (!detail.isEmpty()) telemetry.addLine(detail);
            telemetry.addLine(buttons);
            telemetry.update();
            char pressed = button();
            for (char option : allowed) if (pressed == option) return pressed;
        }
        return ' ';
    }

    private char button() {
        sleep(20);
        if (gamepad1.aWasPressed()) return 'a';
        if (gamepad1.bWasPressed()) return 'b';
        if (gamepad1.xWasPressed()) return 'x';
        if (gamepad1.yWasPressed()) return 'y';
        if (gamepad1.dpadUpWasPressed()) return 'u';
        if (gamepad1.dpadDownWasPressed()) return 'd';
        if (gamepad1.dpadLeftWasPressed()) return 'l';
        if (gamepad1.dpadRightWasPressed()) return 'r';
        return ' ';
    }

    private void drainButtons() {
        while (button() != ' ' && !isStopRequested()) idle();
    }

    private Map<String, String> run(Step step, char choice) throws InterruptedException {
        if (step == Step.MOTORS) return motors();
        if (step == Step.PODS) return pods();
        if (step == Step.DRIVE_CHECK) return driveCheck();
        if (step == Step.LINE_TEST) return lineTest();
        if (choice == 'x') {
            return step == Step.OFFSETS ? offsetsByHand() : OfficialSteps.estimateBraking(step, tune);
        }

        holdStill(step.title + ". It is about to move. B or Stop stops it.");
        return new OfficialSteps(hardwareMap, telemetry,
                h -> stepLocalizer = makeLocalizer(true, step != Step.OFFSETS), h -> safeDrive(step))
                .run(step, tune, distances[step.ordinal()]);
    }

    private SafeDrive safeDrive(Step step) {
        ElapsedTime timer = new ElapsedTime();
        boolean[] driving = {false};
        return new SafeDrive(makeDrivetrain(), () -> {
            if (!driving[0]) timer.reset();
            driving[0] = true;
            if (isStopRequested()) return "Stop was pressed.";
            if (gamepad1.b) return "You stopped it with B.";
            if (timer.seconds() > step.timeoutSeconds) {
                return "It was stopped after " + (int) step.timeoutSeconds + " seconds, which is too long.";
            }
            return null;
        });
    }

    private void holdStill(String next) {
        telemetry.addLine("HOLD THE ROBOT STILL");
        telemetry.addLine(next);
        telemetry.update();
    }

    private Map<String, String> motors() {
        Map<String, String> results = new HashMap<>();
        List<String> wheels = new ArrayList<>(Arrays.asList(WHEELS));
        Collection<String> names = motorNames();
        if (names.size() < 4) {
            throw new IllegalStateException("The robot configuration has " + names.size() + " motors: " + names
                    + ". It needs 4 drive motors.");
        }
        int number = 0;
        for (String name : names) {
            number++;
            if (wheels.isEmpty()) break;
            boolean spun = false;
            boolean answered = false;
            int pick = 0;
            while (gamepad1.a && !isStopRequested()) sleep(20);
            drainButtons();
            while (!answered) {
                if (isStopRequested()) return null;
                spun |= gamepad1.a;
                spinMotor(name, gamepad1.a ? SPIN_POWER : 0);
                telemetry.addLine("Motor " + number + " of " + names.size() + ": \"" + name + "\"");
                telemetry.addLine("Is this an arm, a lift or anything else that is not a wheel? Press X. Do not spin it.");
                telemetry.addLine("1. Hold A to spin it. Keep hands away. Watch which wheel turns.");
                telemetry.addLine("2. D-pad left/right until this says the wheel that turned:  > " + wheels.get(pick) + " <");
                telemetry.addLine("3. Watch the TOP of that wheel while you hold A.");
                telemetry.addLine("   D-pad UP = the top moves toward the FRONT of the robot");
                telemetry.addLine("   D-pad DOWN = the top moves toward the BACK");
                telemetry.addLine("X = not a drive wheel, or nothing turned.   B = list");
                telemetry.update();
                char pressed = button();
                if (pressed == 'b') return null;
                if (pressed == 'l') pick = (pick + wheels.size() - 1) % wheels.size();
                if (pressed == 'r') pick = (pick + 1) % wheels.size();
                answered = spun && (pressed == 'u' || pressed == 'd' || pressed == 'x');
                if (answered && pressed != 'x') {
                    String wheel = key(wheels.remove(pick));
                    results.put(wheel + "Name", name);
                    results.put(wheel + "Direction", pressed == 'u' ? "FORWARD" : "REVERSE");
                }
            }
            spinMotor(name, 0);
        }
        if (wheels.isEmpty()) return results;
        throw new IllegalStateException("No motor was picked for " + wheels
                + ". Check its cables and its port in the robot configuration, then do this step again.");
    }

    private Map<String, String> pods() {
        Pose forward = push(false, "Push the robot FORWARD about 12 inches, then press A.");
        if (forward == null) return null;
        checkPod("forward", "X", forward.x(), forward.y());
        Pose left = push(false, "Push the robot straight LEFT about 12 inches, leave 2 ft clear on every side, then press A.");
        if (left == null) return null;
        checkPod("sideways", "Y", left.y(), left.x());
        Map<String, String> results = new HashMap<>();
        results.put("pinpointName", pinpointName());
        results.put("xPodDirection", forward.x() < 0 ? "REVERSED" : "FORWARD");
        results.put("yPodDirection", left.y() < 0 ? "REVERSED" : "FORWARD");
        return results;
    }

    private static void checkPod(String name, String port, double moved, double other) {
        if (Math.abs(moved) >= 5 && Math.abs(moved) > Math.abs(other)) return;
        throw new IllegalStateException(String.format(Locale.US, "The %s pod saw %.1f in and the other pod saw %.1f in. "
                + "Push at least 5 in, straight. If you did, the %s pod must be in the %s port of the Pinpoint.",
                name, moved, other, name, port));
    }

    private Map<String, String> offsetsByHand() {
        Pose turned = push(true, "Turn the robot LEFT half a turn (180 degrees) without sliding it, then press A.");
        return turned == null ? null : OfficialSteps.offsetsByHand(turned);
    }

    private Pose push(boolean useDirections, String instruction) {
        cutPower(false);
        holdStill("Getting the Pinpoint ready...");
        Localizer localizer = makeLocalizer(useDirections, false);
        sleep(1000);
        OfficialSteps.zeroPose(localizer);
        drainButtons();
        while (!isStopRequested()) {
            localizer.update();
            telemetry.addLine(instruction);
            showPose(localizer.pose());
            if (!useDirections) telemetry.addLine("A minus sign is fine here.");
            telemetry.addData("Pinpoint", pinpointStatus());
            telemetry.addLine("B = back to the list");
            telemetry.update();
            char pressed = button();
            if (pressed == 'a') {
                localizer.update();
                return localizer.pose();
            }
            if (pressed == 'b') return null;
        }
        return null;
    }

    private static double signedDegrees(Pose pose) {
        double degrees = Math.toDegrees(pose.heading());
        return degrees > 180 ? degrees - 360 : degrees;
    }

    private void showPose(Pose pose) {
        telemetry.addLine(String.format(Locale.US, "X %.1f in   Y %.1f in   heading %.0f deg",
                pose.x(), pose.y(), signedDegrees(pose)));
    }

    private Map<String, String> driveCheck() {
        holdStill("Getting the Pinpoint ready...");
        Localizer localizer = makeLocalizer(true, true);
        sleep(1000);
        OfficialSteps.zeroPose(localizer);
        ElapsedTime timer = new ElapsedTime();
        Drivetrain drivetrain = new SafeDrive(makeDrivetrain(), () -> isStopRequested() ? "Stop was pressed."
                : timer.seconds() > Step.DRIVE_CHECK.timeoutSeconds ? "It took longer than 2 minutes." : null);
        boolean forward = false;
        boolean left = false;
        boolean turn = false;
        drainButtons();
        while (!isStopRequested()) {
            localizer.update();
            Pose pose = localizer.pose();
            forward |= pose.x() > 12;
            left |= forward && pose.y() > 12;
            turn |= left && signedDegrees(pose) > 60;

            drivetrain.drive(new DrivePowers(-gamepad1.left_stick_y / 2, -gamepad1.left_stick_x / 2,
                    -gamepad1.right_stick_x / 2), true);
            telemetry.addLine("Drive with the sticks (half speed). Do these in order:");
            telemetry.addLine((forward ? "DONE " : "1. ") + "Left stick up, over 1 ft. It drives forward and X goes UP.");
            telemetry.addLine((left ? "DONE " : "2. ") + "Left stick left, over 1 ft. It slides left and Y goes UP.");
            telemetry.addLine((turn ? "DONE " : "3. ") + "Right stick left, 90 degrees. It turns left and heading goes UP.");
            showPose(pose);
            telemetry.addLine(turn ? "Park with 2 ft clear on every side, let go, then A = all good. It spins next." : "Wrong way? B = list. Wheels wrong: redo step 1. Numbers wrong: redo step 2.");
            telemetry.update();
            char pressed = button();
            if (pressed == 'b') return null;
            if (pressed == 'a' && turn) {
                Map<String, String> results = new HashMap<>();
                results.put("driveCheck", "ok");
                return results;
            }
        }
        return null;
    }

    private Map<String, String> lineTest() {
        holdStill("Then it drives. B or Stop stops it.");
        Localizer localizer = makeLocalizer(true, true);
        sleep(1000);
        stepLocalizer = localizer;
        Follower follower = new Follower(localizer, safeDrive(Step.LINE_TEST), new Foresight(tune.foresightConfig()));
        OfficialSteps.zeroPose(localizer);
        Pose far = new Pose(48, 0, 0);
        for (Path path : new Path[]{line(Pose.zero(), far).constant(0), line(far, Pose.zero()).constant(0)}) {
            follower.follow(path);
            do {
                follower.update();
                Pose pose = follower.pose();
                if (Math.abs(pose.y()) > 18 || pose.x() < -18 || pose.x() > 66) {
                    throw new IllegalStateException(String.format(Locale.US,
                            "It left the line at X %.0f, Y %.0f. Redo the drive check.", pose.x(), pose.y()));
                }
            } while (!isStopRequested() && follower.isBusy());
            if (isStopRequested()) return null;
            double miss = follower.pose().distance(path.endPose());
            telemetry.log().add(String.format(Locale.US, "Line test: stopped %.1f in from the target", miss));
            if (miss > 3) {
                throw new IllegalStateException(String.format(Locale.US, "It stopped %.1f in from the target. "
                        + "Check the battery and wheels, then redo the braking and kP steps.", miss));
            }
        }
        Map<String, String> results = new HashMap<>();
        results.put("lineTest", "ok");
        return results;
    }
}

package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.procedures.OfficialSteps;

import java.io.File;
import java.io.IOException;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

import static com.pedropathing.api.Paths.line;

/** Tunes Pedro Pathing 3 from the Driver Station with gamepad 1. Nothing here needs changing. */
@TeleOp(name = "Pedro Tuner", group = "Pedro class")
public class GuidedTuner extends LinearOpMode {
    private static final double SPIN_POWER = 0.3;
    private static final String[] WHEELS = {"FRONT LEFT", "FRONT RIGHT", "BACK LEFT", "BACK RIGHT"};

    private final int[] distances = new int[Step.values().length];
    private Tune tune;

    // ---- The robot. The tests replace these with a pretend one. ----

    protected File folder() {
        return TunedRobot.folder();
    }

    protected double battery() {
        return TunedRobot.battery(hardwareMap);
    }

    protected Drivetrain makeDrivetrain() {
        return new Mecanum(hardwareMap, tune.mecanumConfig());
    }

    protected Localizer makeLocalizer(boolean useDirections, boolean useOffsets) {
        return new PinpointLocalizer(hardwareMap, tune.pinpointConfig(useDirections, useOffsets));
    }

    protected String pinpointStatus() {
        return String.valueOf(hardwareMap.get(GoBildaPinpointDriver.class, RobotSetup.PINPOINT).getDeviceStatus());
    }

    /** Spins one motor with its direction set to FORWARD, like the official Mecanum tuner. */
    protected void spinMotor(int index, double power) {
        DcMotor motor = hardwareMap.get(DcMotor.class, motorNames()[index]);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setPower(power);
    }

    /**
     * The official steps count on the SDK to cut the motors when their OpMode ends. This OpMode keeps
     * running, so it writes 0 to every motor itself after each step.
     */
    protected void cutPower(boolean brake) {
        for (String name : motorNames()) {
            DcMotor motor = hardwareMap.tryGet(DcMotor.class, name);
            if (motor == null) continue;
            motor.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0);
        }
    }

    private static String[] motorNames() {
        return new String[]{RobotSetup.FRONT_LEFT, RobotSetup.FRONT_RIGHT, RobotSetup.BACK_LEFT, RobotSetup.BACK_RIGHT};
    }

    // ---- Screens ----

    @Override
    public void runOpMode() throws InterruptedException {
        for (Step step : Step.values()) distances[step.ordinal()] = step.defaultDistance();

        boolean named = !RobotSetup.ROBOT_NAME.trim().isEmpty() && !RobotSetup.ROBOT_NAME.equals("CHANGE ME");
        Tune.Loaded saved = Tune.load(folder(), RobotSetup.ROBOT_NAME);
        telemetry.addLine("PEDRO TUNER for " + RobotSetup.ROBOT_NAME);
        telemetry.addLine(named ? saved.message : "First set ROBOT_NAME in RobotSetup.java and send the code again.");
        telemetry.addData("Battery", TunedRobot.batteryText(battery()));
        telemetry.addLine("Use gamepad 1. Press Play. Nothing moves until you press A on a step.");
        telemetry.update();
        waitForStart();
        if (!named || isStopRequested()) return;

        try {
            if (saved.status == Tune.Status.OK) {
                tune = saved.tune;
            } else {
                if (saved.status != Tune.Status.NONE) {
                    ask(saved.message, "To keep it, press Stop now.",
                            "X = start a new tune (the old file is renamed old-tune.txt)", 'x');
                    if (isStopRequested()) return;
                    Tune.setAside(folder());
                }
                tune = new Tune(RobotSetup.ROBOT_NAME);
            }
            menu();
        } catch (IOException e) {
            ask("COULD NOT SAVE: " + e.getMessage(), "Restart the robot and try again.", "Press Stop.");
        }
    }

    private void menu() throws InterruptedException, IOException {
        Step[] steps = Step.values();
        int cursor = firstUnfinished();
        drainButtons();
        while (!isStopRequested()) {
            telemetry.addLine("PEDRO TUNER for " + tune.robot);
            for (Step step : steps) {
                telemetry.addLine((step.ordinal() == cursor ? "> " : "   ") + (step.ordinal() + 1) + ". " + step.title
                        + (tune.done(step) ? "  DONE" : ""));
            }
            if (!tune.complete()) telemetry.addLine("Every finished step is saved.");
            else telemetry.addLine(RobotSetup.USE_SAVED_TUNE ? "TUNE COMPLETE. Your paths use this saved file."
                    : "TUNE COMPLETE, but USE_SAVED_TUNE is false, so paths use Constants.java.");
            telemetry.addData("Battery", TunedRobot.batteryText(battery()));
            telemetry.addLine("D-pad = move, A = open, X = show Java, Y = start over");
            telemetry.update();

            switch (button()) {
                case 'u':
                    cursor = (cursor + steps.length - 1) % steps.length;
                    break;
                case 'd':
                    cursor = (cursor + 1) % steps.length;
                    break;
                case 'a':
                    open(steps[cursor]);
                    cursor = firstUnfinished();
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
                        tune = new Tune(RobotSetup.ROBOT_NAME);
                        cursor = 0;
                    }
                    break;
                default:
            }
        }
    }

    private int firstUnfinished() {
        for (Step step : Step.values()) if (!tune.done(step)) return step.ordinal();
        return Step.LINE_TEST.ordinal();
    }

    private void open(Step step) throws InterruptedException, IOException {
        Step missing = step.missing(tune);
        if (missing != null) {
            ask(step.title + " can't run yet.", "First finish step " + (missing.ordinal() + 1) + ": " + missing.title + ".",
                    "B = back", 'b');
            return;
        }
        while (!isStopRequested()) {
            char choice = intro(step);
            if (choice == 'b') return;
            String problem;
            try {
                Map<String, String> results = run(step, choice);
                if (results == null || isStopRequested()) return;
                tune.finish(step, results);
                tune.save(folder());
                cutPower(true);
                StringBuilder numbers = new StringBuilder();
                for (String key : step.keys) numbers.append(key).append(" = ").append(tune.get(key)).append("\n");
                ask(step.title + ": DONE AND SAVED", numbers.toString().trim(), "A = continue", 'a');
                return;
            } catch (RuntimeException e) {
                if (isStopRequested()) return;
                problem = e.getMessage() == null ? e.toString() : e.getMessage();
            } finally {
                cutPower(true);
            }
            if (ask(step.title + " did not finish. Nothing from it was saved.", problem,
                    "A = try again, B = list", 'a', 'b') == 'b') return;
        }
    }

    /** Explains the step and waits. Nothing moves before this returns 'a' or 'x'. */
    private char intro(Step step) {
        int shortest = step.defaultDistance() / 2;
        drainButtons();
        while (!isStopRequested()) {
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
            telemetry.addLine("A = start, B = back" + (step == Step.OFFSETS ? ", X = turn it by hand instead" : ""));
            if (step.timeoutSeconds > 0 && step != Step.DRIVE_CHECK) {
                telemetry.addLine("It moves about 2 seconds after A. B or Stop stops it.");
            }
            telemetry.update();

            char pressed = button();
            int i = step.ordinal();
            if (step.hasDistance && pressed == 'l') distances[i] = Math.max(shortest, distances[i] - 6);
            if (step.hasDistance && pressed == 'r') distances[i] = Math.min(72, distances[i] + 6);
            if (pressed == 'a' || pressed == 'b' || (pressed == 'x' && step == Step.OFFSETS)) return pressed;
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

    /** Shows a message until one of the allowed buttons (or Stop) is pressed. */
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

    /** Forgets old presses, so a press from the last screen can't start the next step. */
    private void drainButtons() {
        while (button() != ' ' && !isStopRequested()) idle();
    }

    // ---- Steps ----

    /** Returns the step's numbers, or null if the student went back. A failed step throws. */
    private Map<String, String> run(Step step, char choice) throws InterruptedException {
        if (step == Step.MOTORS) return motors();
        if (step == Step.PODS) return pods();
        if (step == Step.DRIVE_CHECK) return driveCheck();
        if (step == Step.LINE_TEST) return lineTest();
        if (choice == 'x') return offsetsByHand();

        holdStill(step.title + " starts in about 2 seconds. B or Stop stops it.");
        return new OfficialSteps(hardwareMap, telemetry,
                h -> makeLocalizer(true, step != Step.OFFSETS), h -> safeDrive(step))
                .run(step, tune, distances[step.ordinal()]);
    }

    /** Stops the step on B, on Stop, and when its time runs out. */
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
        for (int i = 0; i < WHEELS.length; i++) {
            String key = Step.MOTORS.keys[i];
            boolean spun = false;
            drainButtons();
            while (!results.containsKey(key)) {
                if (isStopRequested()) return null;
                spun |= gamepad1.a;
                spinMotor(i, gamepad1.a ? SPIN_POWER : 0);
                telemetry.addLine("Wheel " + (i + 1) + " of 4: " + WHEELS[i] + " (named \"" + motorNames()[i] + "\")");
                telemetry.addLine("Hold A to spin it. Watch the TOP of the wheel.");
                telemetry.addLine("D-pad up = the top moves toward the FRONT of the robot");
                telemetry.addLine("D-pad down = the top moves toward the BACK");
                telemetry.addLine("X = a different wheel spun, or nothing spun");
                telemetry.addLine("B = back to the list");
                telemetry.update();
                char pressed = button();
                if (pressed == 'b') return null;
                if (pressed == 'x') {
                    throw new IllegalStateException("Fix the " + WHEELS[i] + " motor. The code calls it \"" + motorNames()[i]
                            + "\". Check its port in the robot configuration and its cables.");
                }
                if (spun && pressed == 'u') results.put(key, "FORWARD");
                if (spun && pressed == 'd') results.put(key, "REVERSE");
            }
            spinMotor(i, 0);
        }
        return results;
    }

    /** The same test as the official PinpointForwardDirection and PinpointStrafeDirection. */
    private Map<String, String> pods() {
        Pose forward = push(false, "Push the robot FORWARD about 12 inches, then press A.");
        if (forward == null) return null;
        checkPod("forward", "X", forward.x(), forward.y());
        Pose left = push(false, "Push the robot straight LEFT about 12 inches, then press A.");
        if (left == null) return null;
        checkPod("sideways", "Y", left.y(), left.x());
        Map<String, String> results = new HashMap<>();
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

    /** Shows the position while the robot is moved by hand. Returns null if B was pressed. */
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
            // In order, because the numbers only match the sticks until the robot turns.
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
            telemetry.addLine(turn ? "A = all good" : "Wrong way? B = list. Wheels wrong: redo step 1. Numbers wrong: redo step 2.");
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
                        + "Check the battery and wheels, then redo steps 11 to 14.", miss));
            }
        }
        Map<String, String> results = new HashMap<>();
        results.put("lineTest", "ok");
        return results;
    }
}

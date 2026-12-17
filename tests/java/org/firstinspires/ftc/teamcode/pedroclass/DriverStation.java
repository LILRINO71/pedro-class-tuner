package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.localization.Localizer;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.io.File;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;

/** Runs the real GuidedTuner OpMode against a FakeRobot, with a pretend screen, gamepad and Stop button. */
class DriverStation {
    final FakeRobot robot;
    final Gamepad pad = new Gamepad();
    private final StringBuffer drawing = new StringBuffer();
    volatile String screen = "";
    volatile Throwable crash;
    private final Thread thread;
    private final GuidedTuner opMode;

    static Telemetry telemetry(StringBuffer drawing, java.util.function.Consumer<String> onUpdate) {
        Object log = Proxy.newProxyInstance(DriverStation.class.getClassLoader(), new Class[]{Telemetry.Log.class}, (p, m, a) -> null);
        return (Telemetry) Proxy.newProxyInstance(DriverStation.class.getClassLoader(), new Class[]{Telemetry.class}, (p, m, a) -> {
            switch (m.getName()) {
                case "addLine": if (a != null) drawing.append(a[0]).append('\n'); return null;
                case "addData": drawing.append(a[0]).append(": ").append(a[1]).append('\n'); return null;
                case "log": return log;
                case "update":
                    onUpdate.accept(drawing.toString());
                    drawing.setLength(0);
                    return true;
                default: return null;
            }
        });
    }

    DriverStation(FakeRobot robot, File folder) throws Exception {
        this.robot = robot;
        opMode = new GuidedTuner() {
            @Override protected File folder() { return folder; }
            @Override protected String robotName() { return "Robot 2"; }
            @Override protected java.util.Collection<String> pinpointNames() { return java.util.Collections.singleton("pinpoint"); }
            @Override protected String pinpointStatus() { return "READY"; }
            @Override protected Localizer makeLocalizer(boolean useDirections, boolean useOffsets) {
                Tune tune = tune();
                return robot.pods(useDirections && tune.get("xPodDirection").equals("REVERSED"),
                        useDirections && tune.get("yPodDirection").equals("REVERSED"),
                        useOffsets ? tune.number("xPodOffset") : 0, useOffsets ? tune.number("yPodOffset") : 0);
            }
            private Tune tune() {
                try {
                    Field field = GuidedTuner.class.getDeclaredField("tune");
                    field.setAccessible(true);
                    return (Tune) field.get(this);
                } catch (ReflectiveOperationException e) {
                    throw new AssertionError(e);
                }
            }
        };
        opMode.hardwareMap = robot.hardwareMap;
        opMode.gamepad1 = new Gamepad();
        opMode.telemetry = telemetry(drawing, text -> screen = text);
        set("isStarted", true);
        thread = new Thread(() -> {
            try {
                opMode.runOpMode();
            } catch (InterruptedException e) {
                // Stop was pressed.
            } catch (Throwable e) {
                crash = e;
            }
        });
        thread.start();
    }

    private void set(String field, boolean value) throws Exception {
        setFlag(opMode, field, value);
    }

    static void setFlag(com.qualcomm.robotcore.eventloop.opmode.OpMode opMode, String field, boolean value) throws Exception {
        Field f = Class.forName("com.qualcomm.robotcore.eventloop.opmode.OpModeInternal").getDeclaredField(field);
        f.setAccessible(true);
        f.set(opMode, value);
    }

    void send() {
        opMode.gamepad1.copy(pad);
    }

    void press(char button) throws Exception {
        hold(button, true);
        Thread.sleep(30);
        hold(button, false);
        Thread.sleep(60);
    }

    void hold(char button, boolean down) {
        switch (button) {
            case 'a': pad.a = down; break;
            case 'b': pad.b = down; break;
            case 'x': pad.x = down; break;
            case 'y': pad.y = down; break;
            case 'u': pad.dpad_up = down; break;
            case 'd': pad.dpad_down = down; break;
            case 'l': pad.dpad_left = down; break;
            case 'r': pad.dpad_right = down; break;
            default: throw new IllegalArgumentException();
        }
        send();
    }

    void await(String text, double seconds) throws Exception {
        long end = System.nanoTime() + (long) (seconds * 1e9);
        while (!screen.contains(text)) {
            if (crash != null) throw new AssertionError("OpMode crashed", crash);
            if (System.nanoTime() > end) throw new AssertionError("Never saw \"" + text + "\". Screen:\n" + screen);
            Thread.sleep(5);
        }
        Thread.sleep(60);
    }

    /** What the SDK does on Stop: set the flag, interrupt the OpMode thread, wait for it. */
    void stop() throws Exception {
        set("stopRequested", true);
        thread.interrupt();
        thread.join(900);
        if (thread.isAlive()) throw new AssertionError("The OpMode did not stop within 900 ms.");
        if (crash != null) throw new AssertionError("OpMode crashed on Stop", crash);
    }

    private static final String[] WHEELS = {"FRONT LEFT", "FRONT RIGHT", "BACK LEFT", "BACK RIGHT"};

    private void findMotors() throws Exception {
        String[] sorted = {"arm", "leftBack", "leftFront", "rightBack", "rightFront"};
        for (int n = 0; n < sorted.length; n++) {
            await("Motor " + (n + 1) + " of 5: \"" + sorted[n] + "\"", 2);
            if (!robot.motorsOff()) throw new AssertionError("It spun before A was held");
            hold('a', true);
            Thread.sleep(80);
            int wheel = java.util.Arrays.asList(FakeRobot.NAMES).indexOf(sorted[n]);
            if (Math.abs(wheel < 0 ? robot.armPower : robot.power[wheel]) != 0.3) throw new AssertionError(sorted[n] + " did not spin");
            hold('a', false);
            Thread.sleep(80);
            if (!robot.motorsOff()) throw new AssertionError("It kept spinning after A was released");
            if (wheel < 0) {
                press('x');
                continue;
            }
            for (int i = 0; i < 4 && !screen.contains("> " + WHEELS[wheel] + " <"); i++) press('r');
            press(FakeRobot.WHEEL_DIRECTIONS[wheel].name().equals("FORWARD") ? 'u' : 'd');
        }
    }

    void pushPods() throws Exception {
        await("FORWARD about 12", 4);
        robot.push(12, 0, 0);
        press('a');
        await("LEFT about 12", 4);
        robot.push(0, 12, 0);
        press('a');
    }

    /** Does what a careful student would do. Returns true if the tuner waited for a button before this step. */
    boolean doStep(Step step, java.util.function.BooleanSupplier saved) throws Exception {
        String paused = "STEP " + (step.ordinal() + 1) + " of";
        String alone = step == Step.DRIVE_CHECK ? "Do these in order" : "IN 5\nStep " + (step.ordinal() + 1) + ": ";
        long end = System.nanoTime() + 5_000_000_000L;
        while (!screen.contains(paused) && !screen.contains(alone)) {
            if (System.nanoTime() > end) throw new AssertionError("Never got to " + step + ". Screen:\n" + screen);
            Thread.sleep(5);
        }
        boolean waited = screen.contains(paused);
        if (!robot.motorsOff()) throw new AssertionError("Motors on before " + step);
        if (waited) {
            Thread.sleep(60);
            press('a');
        }
        if (step.movesByItself()) {
            long start = System.nanoTime();
            while (robot.motorsOff()) Thread.sleep(5);
            double seconds = (System.nanoTime() - start) / 1e9;
            if (seconds < (waited ? 2.8 : 4.8)) throw new AssertionError("The countdown was only " + seconds + " s");
        }
        if (step == Step.MOTORS) findMotors();
        if (step == Step.PODS) pushPods();
        if (step == Step.DRIVE_CHECK) {
            await("Do these in order", 4);
            pad.left_stick_y = -1;
            send();
            await("DONE Left stick up", 4);
            pad.left_stick_y = 0;
            pad.left_stick_x = -1;
            send();
            await("DONE Left stick left", 4);
            pad.left_stick_x = 0;
            pad.right_stick_x = -1;
            send();
            await("A = all good", 4);
            pad.right_stick_x = 0;
            send();
            press('a');
        }
        end = System.nanoTime() + (long) ((step.timeoutSeconds + 5) * 1e9);
        while (!saved.getAsBoolean()) {
            if (crash != null) throw new AssertionError("OpMode crashed", crash);
            if (System.nanoTime() > end || screen.contains("did not finish")) throw new AssertionError(step + " failed. Screen:\n" + screen);
            Thread.sleep(20);
        }
        if (!robot.motorsOff()) throw new AssertionError("Motors still on after " + step);
        return waited;
    }
}

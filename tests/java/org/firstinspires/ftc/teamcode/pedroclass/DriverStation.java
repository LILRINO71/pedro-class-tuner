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

    /** Opens the highlighted step and does what a careful student would do. Returns when it is saved. */
    void doStep(Step step) throws Exception {
        await("> " + (step.ordinal() + 1) + ". ", 2);
        press('a');
        await("STEP " + (step.ordinal() + 1) + " of", 2);
        press('a');
        switch (step) {
            case MOTORS:
                for (int i = 0; i < 4; i++) {
                    await("Wheel " + (i + 1) + " of 4", 2);
                    hold('a', true);
                    Thread.sleep(80);
                    if (Math.abs(robot.power[i]) != 0.3) throw new AssertionError("Wheel " + i + " did not spin");
                    hold('a', false);
                    Thread.sleep(80);
                    if (!robot.motorsOff()) throw new AssertionError("Wheel kept spinning after A was released");
                    press(FakeRobot.WHEEL_DIRECTIONS[i].name().equals("FORWARD") ? 'u' : 'd');
                }
                break;
            case PODS:
                await("FORWARD about 12", 4);
                robot.push(12, 0, 0);
                press('a');
                await("LEFT about 12", 4);
                robot.push(0, 12, 0);
                press('a');
                break;
            case DRIVE_CHECK:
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
                break;
            default:
        }
        await("DONE AND SAVED", step.timeoutSeconds + 5);
        if (!robot.motorsOff()) throw new AssertionError("Motors still on after " + step);
        press('a');
    }
}

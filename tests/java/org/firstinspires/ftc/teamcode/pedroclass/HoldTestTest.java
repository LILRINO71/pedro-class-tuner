package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

/** Runs the real Hold Test OpMode against the pretend robot. */
public class HoldTestTest {
    private final FakeRobot robot = new FakeRobot();
    private final Gamepad pad = new Gamepad();
    private final StringBuffer drawing = new StringBuffer();
    private volatile String screen = "";
    private volatile Throwable crash;
    private HoldTest opMode;
    private Thread thread;

    @Before public void setUp() throws Exception {
        TunedRobot.testRobot = text -> {
            Tune tune = StudentPathsTest.goodTune();
            return new TunedRobot(new SafeFollower(robot.pods(true, false, 3, -5),
                    new Mecanum(robot.hardwareMap, tune.mecanumConfig()), new Foresight(tune.foresightConfig()), text), "TEST");
        };
        opMode = new HoldTest();
        opMode.hardwareMap = robot.hardwareMap;
        opMode.gamepad1 = new Gamepad();
        opMode.telemetry = DriverStation.telemetry(drawing, text -> screen = text);
        DriverStation.setFlag(opMode, "isStarted", true);
        thread = new Thread(() -> {
            try {
                opMode.runOpMode();
            } catch (Throwable e) {
                crash = e;
            }
        });
        thread.start();
    }

    @After public void tearDown() throws Exception {
        DriverStation.setFlag(opMode, "stopRequested", true);
        thread.interrupt();
        thread.join(900);
        TunedRobot.testRobot = null;
        assertFalse(thread.isAlive());
        assertNull(crash);
        assertTrue(robot.motorsOff());
    }

    private void await(String text, double seconds) throws Exception {
        long end = System.nanoTime() + (long) (seconds * 1e9);
        while (!screen.contains(text)) {
            if (crash != null) throw new AssertionError("OpMode crashed", crash);
            if (System.nanoTime() > end) throw new AssertionError("Never saw \"" + text + "\". Screen:\n" + screen);
            Thread.sleep(5);
        }
    }

    private void hold(char button, boolean down) {
        if (button == 'a') pad.a = down; else pad.b = down;
        opMode.gamepad1.copy(pad);
    }

    private void pushAndWait(double x, double y, double degrees) throws Exception {
        robot.push(x, y, Math.toRadians(degrees));
        await("AWAY", 1);
        await("ON THE SPOT", 6);
        Thread.sleep(700);
        assertTrue(screen, screen.contains("ON THE SPOT"));
    }

    @Test(timeout = 60_000) public void comesBackAfterEveryPush() throws Exception {
        await("ON THE SPOT", 3);
        double[][] pushes = {{5, 0, 0}, {-5, 0, 0}, {0, 5, 0}, {0, -5, 0}, {0, 0, 20}, {3, -3, -15}, {20, 0, 0}, {0, -30, 0}, {0, 0, 90}, {-15, 10, 120}};
        for (double[] push : pushes) pushAndWait(push[0], push[1], push[2]);
    }

    @Test(timeout = 30_000) public void holdsAgainWhenThePinpointComesBack() throws Exception {
        await("ON THE SPOT", 3);
        for (int i = 0; i < 2; i++) {
            robot.podsUnplugged = true;
            await("WAITING FOR THE PINPOINT", 2);
            assertTrue("no blind driving", robot.motorsOff());
            robot.push(6, 0, 0);
            Thread.sleep(500);
            assertTrue("no blind driving", robot.motorsOff());
            robot.podsUnplugged = false;
            await("ON THE SPOT", 4);
            assertTrue(robot.heading < 0.1);
        }
        pushAndWait(5, 5, 0);
    }

    @Test(timeout = 30_000) public void stopsIfItDrivesAway() throws Exception {
        await("ON THE SPOT", 3);
        robot.push(60, 0, 0);
        await("not coming back", 2);
        assertTrue(robot.motorsOff());
    }

    @Test(timeout = 30_000) public void bLetsGoAndAHoldsAgain() throws Exception {
        await("ON THE SPOT", 3);
        robot.push(5, 0, 0);
        await("AWAY", 1);
        hold('b', true);
        await("You let go with B", 1);
        assertTrue(robot.motorsOff());
        hold('b', false);
        Thread.sleep(300);
        assertTrue(robot.motorsOff());
        hold('a', true);
        await("ON THE SPOT", 2);
        hold('a', false);
        pushAndWait(0, 6, 0);
    }
}

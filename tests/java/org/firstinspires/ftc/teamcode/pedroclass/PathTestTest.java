package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

/** Runs the real Path Test OpMode against the pretend robot. */
public class PathTestTest {
    private final FakeRobot robot = new FakeRobot();
    private final Gamepad pad = new Gamepad();
    private final StringBuffer drawing = new StringBuffer();
    private volatile String screen = "";
    private volatile Throwable crash;
    private PathTest opMode;
    private Thread thread;

    @Before public void setUp() throws Exception {
        TunedRobot.testRobot = text -> {
            Tune tune = StudentPathsTest.goodTune();
            return new TunedRobot(new SafeFollower(robot.pods(true, false, 3, -5),
                    new Mecanum(robot.hardwareMap, tune.mecanumConfig()), new Foresight(tune.foresightConfig()), text), "TEST");
        };
        opMode = new PathTest();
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

    private void startDriving() throws Exception {
        await("A = drive", 2);
        assertTrue("nothing moves before A", robot.motorsOff());
        pad.a = true;
        opMode.gamepad1.copy(pad);
        Thread.sleep(60);
        pad.a = false;
        opMode.gamepad1.copy(pad);
        await("IN 3", 1);
        Thread.sleep(2000);
        assertTrue("nothing moves in the countdown", robot.motorsOff());
        await("Driving: Forward", 3);
        while (robot.motorsOff()) Thread.sleep(5);
    }

    @Test(timeout = 90_000) public void everyPathIsGood() throws Exception {
        startDriving();
        await("PATH TEST", 70);
        System.out.println(screen);
        assertTrue(screen, screen.contains("ALL PATHS GOOD"));
        assertFalse(screen, screen.contains("BAD"));
    }

    @Test(timeout = 30_000) public void bStopsIt() throws Exception {
        startDriving();
        pad.b = true;
        opMode.gamepad1.copy(pad);
        Thread.sleep(80);
        assertTrue(robot.motorsOff());
        await("You stopped it with B", 2);
    }

    @Test(timeout = 30_000) public void unpluggedPinpointStopsIt() throws Exception {
        startDriving();
        robot.podsUnplugged = true;
        Thread.sleep(900);
        assertTrue(robot.motorsOff());
        await("STOPPED: The Pinpoint stopped answering", 2);
    }
}

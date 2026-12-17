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

    private void startHolding() throws Exception {
        await("A = hold this spot", 2);
        assertTrue("nothing moves before A", robot.motorsOff());
        pad.a = true;
        opMode.gamepad1.copy(pad);
        Thread.sleep(60);
        pad.a = false;
        opMode.gamepad1.copy(pad);
        await("ON THE SPOT", 2);
    }

    @Test(timeout = 30_000) public void comesBackAfterAPush() throws Exception {
        startHolding();
        for (double[] push : new double[][]{{5, 0, 0}, {-5, 0, 0}, {0, 5, 0}, {0, -5, 0}, {0, 0, Math.toRadians(20)}, {3, -3, Math.toRadians(-15)}}) {
            robot.push(push[0], push[1], push[2]);
            await("AWAY", 1);
            await("ON THE SPOT", 3);
            Thread.sleep(700);
            assertTrue(screen, screen.contains("ON THE SPOT"));
        }
    }

    @Test(timeout = 30_000) public void letsGoWhenPushedTooFar() throws Exception {
        startHolding();
        robot.push(20, 0, 0);
        await("It let go", 2);
        assertTrue(robot.motorsOff());
    }

    @Test(timeout = 30_000) public void unpluggedPinpointLetsGo() throws Exception {
        startHolding();
        robot.podsUnplugged = true;
        await("STOPPED: The Pinpoint stopped answering", 2);
        assertTrue(robot.motorsOff());
    }

    @Test(timeout = 30_000) public void bLetsGo() throws Exception {
        startHolding();
        robot.push(5, 0, 0);
        await("AWAY", 1);
        pad.b = true;
        opMode.gamepad1.copy(pad);
        await("You let go with B", 1);
        assertTrue(robot.motorsOff());
    }
}

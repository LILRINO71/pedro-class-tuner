package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;

import org.firstinspires.ftc.teamcode.pedroclass.paths.ExamplePath;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;

import static org.junit.Assert.*;

/** Runs the real OpModes and the real official steps against the pretend robot. Takes a few minutes. */
public class FakeRobotTest {
    @Rule public TemporaryFolder temp = new TemporaryFolder();
    private FakeRobot robot;
    private DriverStation station;

    @Before public void setUp() {
        RobotSetup.ROBOT_NAME = "Robot 2";
        robot = new FakeRobot(RobotSetup.FRONT_LEFT, RobotSetup.FRONT_RIGHT, RobotSetup.BACK_LEFT, RobotSetup.BACK_RIGHT);
    }

    @After public void tearDown() throws Exception {
        if (station != null) station.stop();
    }

    private void turnOn() throws Exception {
        station = new DriverStation(robot, temp.getRoot());
    }

    private Tune saved() {
        Tune.Loaded loaded = Tune.load(temp.getRoot(), "Robot 2");
        assertEquals(loaded.message, Tune.Status.OK, loaded.status);
        return loaded.tune;
    }

    private void near(String key, double expected, double tolerance) {
        assertEquals(key, expected, saved().number(key), tolerance);
    }

    @Test(timeout = 400_000) public void wholeTuneWithAStopInTheMiddleThenTheExamplePath() throws Exception {
        turnOn();
        for (Step step : Step.values()) {
            if (step == Step.STRAFE_VELOCITY) {
                // Press Stop while the robot is driving at full power, then turn it back on.
                station.press('a');
                station.await("STEP 8", 2);
                station.press('a');
                while (robot.motorsOff()) Thread.sleep(5);
                Thread.sleep(200);
                station.stop();
                assertFalse(saved().done(step));
                assertTrue(saved().done(Step.FORWARD_VELOCITY));
                robot.power[0] = robot.power[1] = robot.power[2] = robot.power[3] = 0; // the SDK does this on Stop
                turnOn();
            }
            station.doStep(step);
            System.out.println("finished " + step + " " + new java.util.TreeMap<>(values(step)));
        }
        station.await("TUNE COMPLETE", 2);
        station.press('x');
        station.await("Constants.java, page 1", 2);
        station.press('r');
        station.await("page 2", 2);

        assertEquals("REVERSE", saved().get("frontLeftDirection"));
        assertEquals("FORWARD", saved().get("frontRightDirection"));
        assertEquals("REVERSED", saved().get("xPodDirection"));
        assertEquals("FORWARD", saved().get("yPodDirection"));
        near("xPodOffset", FakeRobot.X_POD_OFFSET, 0.15);
        near("yPodOffset", FakeRobot.Y_POD_OFFSET, 0.15);
        near("forwardVelocity", FakeRobot.FORWARD_SPEED, 2);
        near("strafeVelocity", FakeRobot.STRAFE_SPEED, 2);
        near("headingLinear", FakeRobot.MOTOR_TAU, 0.03);
        near("forwardLinear", FakeRobot.MOTOR_TAU, 0.03);
        near("strafeLinear", FakeRobot.MOTOR_TAU, 0.03);
        near("headingKP", FakeRobot.MOTOR_TAU * 144 / FakeRobot.TURN_SPEED, 0.5);
        near("coast", 1 / FakeRobot.FORWARD_SPEED, 0.001);
        near("forwardPrimary", FakeRobot.MOTOR_TAU * 10.2 * 10.2 / FakeRobot.FORWARD_SPEED, 0.05);
        near("strafePrimary", FakeRobot.MOTOR_TAU * 10.2 * 10.2 / FakeRobot.STRAFE_SPEED, 0.07);
        assertTrue(new File(temp.getRoot(), Tune.JAVA_FILE).exists());

        examplePath(saved());
    }

    private java.util.Map<String, String> values(Step step) {
        java.util.Map<String, String> map = new java.util.HashMap<>();
        for (String key : step.keys) map.put(key, saved().get(key));
        return map;
    }

    private void examplePath(Tune tune) throws Exception {
        String[] screen = {""};
        StringBuffer drawing = new StringBuffer();
        Follower follower = new Follower(
                robot.pods(true, false, tune.number("xPodOffset"), tune.number("yPodOffset")),
                new Mecanum(robot.hardwareMap, tune.mecanumConfig()), new Foresight(tune.foresightConfig()));
        ExamplePath path = new ExamplePath() {
            @Override protected TunedRobot makeRobot() {
                return new TunedRobot(follower, "TEST");
            }
        };
        path.hardwareMap = robot.hardwareMap;
        path.telemetry = DriverStation.telemetry(drawing, text -> screen[0] = text);
        path.init();
        path.init_loop();
        path.telemetry.update();
        assertTrue(screen[0], screen[0].contains("48 in ahead, 0 behind, 24 left, 0 right"));
        assertTrue(robot.motorsOff());
        path.start();
        Pose farthest = Pose.zero();
        long end = System.nanoTime() + 25_000_000_000L;
        do {
            path.loop();
            path.telemetry.update();
            if (follower.pose().y() > farthest.y()) farthest = follower.pose();
        } while (screen[0].contains("Driving...") && System.nanoTime() < end);
        System.out.println("Example path: " + screen[0] + "farthest left " + farthest);
        assertTrue(screen[0], screen[0].startsWith("DONE"));
        assertTrue("went around the curve", farthest.y() > 18);
        assertTrue("came back", follower.pose().distance(Pose.zero()) < 2);
        assertTrue(robot.motorsOff());
    }

    private void saveThrough(Step last) throws Exception {
        TuneFileTest.through("Robot 2", last).save(temp.getRoot());
        if (last.compareTo(Step.OFFSETS) < 0) return;
        // Use the pretend robot's real pod offsets.
        Tune tune = saved();
        java.util.Map<String, String> offsets = new java.util.HashMap<>();
        offsets.put("xPodOffset", "3.0");
        offsets.put("yPodOffset", "-5.0");
        tune.finish(Step.OFFSETS, offsets);
        for (Step step : Step.values()) {
            if (step.compareTo(Step.OFFSETS) > 0 && step.compareTo(last) <= 0) tune.finish(step, TuneFileTest.sample(step));
        }
        tune.save(temp.getRoot());
    }

    private void startStep(Step step) throws Exception {
        station.await("> " + (step.ordinal() + 1) + ". ", 2);
        station.press('a');
        station.await("STEP " + (step.ordinal() + 1), 2);
        assertTrue("nothing moves before A", robot.motorsOff());
        station.press('a');
    }

    @Test(timeout = 60_000) public void bStopsAMovingStepAndSavesNothing() throws Exception {
        saveThrough(Step.HEADING_KP);
        turnOn();
        startStep(Step.FORWARD_VELOCITY);
        while (robot.motorsOff()) Thread.sleep(5);
        Thread.sleep(200);
        station.hold('b', true);
        Thread.sleep(80);
        assertTrue("B cuts the motors", robot.motorsOff());
        station.await("You stopped it with B", 2);
        Thread.sleep(300);
        assertTrue("holding B does not skip the message", station.screen.contains("You stopped it with B"));
        station.hold('b', false);
        assertFalse(saved().done(Step.FORWARD_VELOCITY));
    }

    @Test(timeout = 120_000) public void bStopsEveryStepThatMovesByItself() throws Exception {
        saveThrough(Step.LINE_TEST);
        String before = new String(java.nio.file.Files.readAllBytes(new File(temp.getRoot(), Tune.FILE).toPath()));
        turnOn();
        int tested = 0;
        for (Step step : Step.values()) {
            if (step.timeoutSeconds == 0 || step == Step.DRIVE_CHECK) continue;
            station.await("> 15. ", 2);
            for (int i = Step.LINE_TEST.ordinal(); i > step.ordinal(); i--) station.press('u');
            startStep(step);
            while (robot.motorsOff()) Thread.sleep(5);
            Thread.sleep(300);
            station.hold('b', true);
            Thread.sleep(80);
            assertTrue("B cuts the motors in " + step, robot.motorsOff());
            station.await("You stopped it with B", 2);
            station.hold('b', false);
            Thread.sleep(80);
            station.press('b');
            tested++;
        }
        System.out.println("B stopped " + tested + " steps");
        assertEquals(12, tested);
        assertEquals(before, new String(java.nio.file.Files.readAllBytes(new File(temp.getRoot(), Tune.FILE).toPath())));
    }

    @Test(timeout = 60_000) public void brokenPodStopsTheRobot() throws Exception {
        saveThrough(Step.HEADING_KP);
        robot.forwardPodScale = 0;
        turnOn();
        startStep(Step.FORWARD_VELOCITY);
        station.await("robot isn't moving, check motors and localizer", 8);
        assertTrue(robot.motorsOff());
    }

    @Test(timeout = 60_000) public void offsetsByHandMatchTheRobot() throws Exception {
        saveThrough(Step.PODS);
        turnOn();
        station.await("> 3. ", 2);
        station.press('a');
        station.await("STEP 3", 2);
        station.press('x');
        station.await("half a turn", 4);
        for (int i = 0; i < 175; i++) robot.push(0, 0, Math.toRadians(1));
        station.press('a');
        station.await("DONE AND SAVED", 2);
        near("xPodOffset", FakeRobot.X_POD_OFFSET, 0.01);
        near("yPodOffset", FakeRobot.Y_POD_OFFSET, 0.01);
    }

    @Test(timeout = 60_000) public void lowBatteryWarnsAndLockedStepsExplain() throws Exception {
        robot.volts = 11.4;
        turnOn();
        station.await("11.4 V  LOW!", 2);
        station.press('u');
        station.await("> 15. ", 2);
        station.press('a');
        station.await("First finish step 1", 2);
    }

    @Test(timeout = 60_000) public void anotherRobotsFileAsksFirst() throws Exception {
        TuneFileTest.through("Robot 1", Step.LINE_TEST).save(temp.getRoot());
        turnOn();
        station.await("is for \"Robot 1\" but this robot is \"Robot 2\"", 2);
        station.press('a');
        assertEquals(Tune.Status.OTHER_ROBOT, Tune.load(temp.getRoot(), "Robot 2").status);
        station.press('x');
        station.await("> 1. ", 2);
        assertTrue(new File(temp.getRoot(), "old-tune.txt").exists());
    }

    @Test(timeout = 60_000) public void robotNameHasToBeSet() throws Exception {
        RobotSetup.ROBOT_NAME = "CHANGE ME";
        turnOn();
        station.await("First set ROBOT_NAME", 2);
    }

    @Test public void safeDriveStopsOnTimeoutAndBadNumbers() {
        String[] reason = {null};
        SafeDrive drive = new SafeDrive(new Mecanum(robot.hardwareMap,
                TuneFileTest.through("Robot 2", Step.MOTORS).mecanumConfig()), () -> reason[0]);
        drive.drive(new com.pedropathing.drivetrain.DrivePowers(1, 0, 0), false);
        assertFalse(robot.motorsOff());
        assertThrows(IllegalStateException.class,
                () -> drive.drive(new com.pedropathing.drivetrain.DrivePowers(Double.NaN, 0, 0), false));
        assertTrue(robot.motorsOff());
        drive.drive(new com.pedropathing.drivetrain.DrivePowers(1, 0, 0), false);
        reason[0] = "too long";
        assertThrows(IllegalStateException.class,
                () -> drive.drive(new com.pedropathing.drivetrain.DrivePowers(1, 0, 0), false));
        assertTrue(robot.motorsOff());
    }
}

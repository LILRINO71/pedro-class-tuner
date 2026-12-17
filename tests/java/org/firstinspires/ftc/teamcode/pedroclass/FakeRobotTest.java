package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.revhub.drivetrains.Mecanum;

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
        robot = new FakeRobot();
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

    @Test(timeout = 400_000) public void wholeTuneWithAStopInTheMiddle() throws Exception {
        turnOn();
        java.util.List<Step> waited = new java.util.ArrayList<>();
        for (Step step : Step.values()) {
            if (step == Step.STRAFE_VELOCITY) {
                // Press Stop while the robot is driving at full power, then turn it back on.
                station.await("STEP 11 of", 5);
                station.press('a');
                while (robot.motorsOff()) Thread.sleep(5);
                Thread.sleep(200);
                station.stop();
                assertFalse(saved().done(step));
                assertTrue(saved().done(Step.FORWARD_KP));
                robot.power[0] = robot.power[1] = robot.power[2] = robot.power[3] = 0; // the SDK does this on Stop
                turnOn();
            }
            boolean paused = station.doStep(step, () -> {
                Tune.Loaded loaded = Tune.load(temp.getRoot(), "Robot 2");
                return loaded.status == Tune.Status.OK && loaded.tune.done(step);
            });
            if (paused) waited.add(step);
            System.out.println("finished " + step + " " + new java.util.TreeMap<>(values(step)));
        }
        System.out.println("waited for a button before: " + waited);
        assertEquals(java.util.Arrays.asList(Step.MOTORS, Step.PODS, Step.FORWARD_VELOCITY, Step.FORWARD_DECELERATION, Step.FORWARD_BRAKING,
                Step.STRAFE_VELOCITY, Step.STRAFE_DECELERATION, Step.STRAFE_BRAKING, Step.LINE_TEST), waited);
        station.await("TUNE COMPLETE", 2);
        station.press('x');
        station.await("Constants.java, page 1", 2);
        station.press('r');
        station.await("page 2", 2);

        // Three students' pasted Autos on the file the tuner just saved.
        StudentPathsTest students = new StudentPathsTest();
        students.tuneFile = saved();
        System.out.println("Student Autos on the tune file from this run:");
        students.pastedLineDrives();
        students.pastedCircleGoesAllTheWayAround();
        students.pastedTriangleVisitsEveryCorner();
        students.tearDown();

        for (int i = 0; i < 4; i++) assertEquals(FakeRobot.NAMES[i], saved().get(Step.MOTORS.keys[i]));
        assertEquals("pinpoint", saved().get("pinpointName"));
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
    }

    private java.util.Map<String, String> values(Step step) {
        java.util.Map<String, String> map = new java.util.HashMap<>();
        for (String key : step.keys) map.put(key, saved().get(key));
        return map;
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
        if (saved().done(Step.LINE_TEST)) {
            station.await("> " + (step.ordinal() + 1) + ". ", 2);
            station.press('a');
        }
        station.await("STEP " + (step.ordinal() + 1) + " of", 2);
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

    @Test(timeout = 60_000) public void unpluggedPinpointStopsTheRobot() throws Exception {
        saveThrough(Step.HEADING_KP);
        turnOn();
        startStep(Step.FORWARD_VELOCITY);
        while (robot.motorsOff()) Thread.sleep(5);
        Thread.sleep(200);
        robot.podsUnplugged = true;
        long start = System.nanoTime();
        while (!robot.motorsOff()) Thread.sleep(5);
        assertTrue("stops in under a second", System.nanoTime() - start < 1_000_000_000L);
        station.await("The Pinpoint stopped answering", 2);
        assertFalse(saved().done(Step.FORWARD_VELOCITY));
    }

    @Test(timeout = 200_000) public void shortPinpointDropoutsDoNotSpoilForwardBraking() throws Exception {
        saveThrough(Step.FORWARD_DECELERATION);
        Tune tune = saved();
        java.util.Map<String, String> heading = new java.util.HashMap<>();
        heading.put("headingLinear", "0.2");
        heading.put("headingQuadratic", "0.0");
        tune.finish(Step.HEADING_BRAKING, heading);
        tune.finish(Step.HEADING_KP, java.util.Collections.singletonMap("headingKP", "3.6"));
        tune.save(temp.getRoot());
        turnOn();
        startStep(Step.FORWARD_BRAKING);
        while (robot.motorsOff()) Thread.sleep(5);
        for (int i = 0; !saved().done(Step.FORWARD_BRAKING); i++) {
            assertFalse(station.screen, station.screen.contains("did not finish"));
            robot.podsUnplugged = true;
            Thread.sleep(15);
            robot.podsUnplugged = false;
            Thread.sleep(150 + i % 7 * 20);
        }
        near("forwardLinear", FakeRobot.MOTOR_TAU, 0.05);
    }

    @Test(timeout = 60_000) public void forwardBrakingCanBeSkippedWithAnEstimate() throws Exception {
        Tune tune = TuneFileTest.through("Robot 2", Step.FORWARD_DECELERATION);
        for (Step step : Step.values()) {
            if (step.compareTo(Step.FORWARD_BRAKING) <= 0 || step == Step.LINE_TEST) continue;
            java.util.Map<String, String> values = new java.util.HashMap<>(TuneFileTest.sample(step));
            if (step == Step.FORWARD_KP) {
                values.put("forwardPrimary", Double.toString(FakeRobot.MOTOR_TAU * 10.2 * 10.2 / FakeRobot.FORWARD_SPEED));
                values.put("coast", Double.toString(1 / FakeRobot.FORWARD_SPEED));
            }
            tune.finish(step, values);
        }
        tune.save(temp.getRoot());
        turnOn();
        station.await("X = skip it and use an estimate", 2);
        station.press('x');
        station.await("ESTIMATE SAVED", 2);
        assertTrue(robot.motorsOff());
        assertTrue(saved().complete());
        near("forwardLinear", FakeRobot.MOTOR_TAU, 0.001);
    }

    @Test public void brakingEstimateMatchesTheRealRobot() {
        // Numbers the tuner measured on FTC-W3da. Its strafe braking was measured, so it checks the estimate.
        double speed = 60.2655631320868;
        Tune tune = TuneFileTest.through("Robot 2", Step.LINE_TEST);
        tune.finish(Step.STRAFE_VELOCITY, java.util.Collections.singletonMap("strafeVelocity", Double.toString(speed)));
        java.util.Map<String, String> kP = new java.util.HashMap<>();
        kP.put("strafePrimary", "0.49674557212356385");
        kP.put("strafeSecondary", "0.18353421561351208");
        tune.finish(Step.STRAFE_KP, kP);
        double measured = 0.19005731604246026 * speed + 0.00155741442150435 * speed * speed;
        double linear = Double.parseDouble(org.firstinspires.ftc.teamcode.pedro.procedures.OfficialSteps
                .estimateBraking(Step.STRAFE_BRAKING, tune).get("strafeLinear"));
        assertEquals("inches to stop from full speed", measured, linear * speed, 1);
    }

    @Test(timeout = 60_000) public void offsetsByHandMatchTheRobot() throws Exception {
        saveThrough(Step.PODS);
        turnOn();
        station.await("STEP 3 of", 2);
        station.press('x');
        station.await("half a turn", 4);
        for (int i = 0; i < 175; i++) robot.push(0, 0, Math.toRadians(1));
        station.press('a');
        station.await("Do these in order", 4);
        near("xPodOffset", FakeRobot.X_POD_OFFSET, 0.01);
        near("yPodOffset", FakeRobot.Y_POD_OFFSET, 0.01);
    }

    @Test(timeout = 60_000) public void lowBatteryWarnsAndLockedStepsExplain() throws Exception {
        robot.volts = 11.4;
        turnOn();
        station.await("11.4 V  LOW!", 2);
        station.press('b');
        station.await("> 1. ", 2);
        station.press('u');
        station.await("> 15. ", 2);
        station.press('a');
        station.await("First finish step 1", 2);
    }

    @Test(timeout = 60_000) public void anotherRobotsFileAsksFirst() throws Exception {
        TuneFileTest.through("Robot 1", Step.LINE_TEST).save(temp.getRoot());
        turnOn();
        station.await("is for \"Robot 1\" but this robot is \"Robot 2\"", 2);
        station.press('x');
        station.await("STEP 1 of", 2);
        assertTrue(new File(temp.getRoot(), "old-tune.txt").exists());
    }

    @Test(timeout = 60_000) public void renamedHubKeepsItsTune() throws Exception {
        TuneFileTest.through("Old name", Step.LINE_TEST).save(temp.getRoot());
        turnOn();
        station.await("is for \"Old name\" but this robot is \"Robot 2\"", 2);
        station.press('a');
        station.await("TUNE COMPLETE", 2);
        assertTrue(saved().done(Step.LINE_TEST));
    }

    @Test(timeout = 60_000) public void bInTheCountdownWaits() throws Exception {
        saveThrough(Step.MOTORS);
        turnOn();
        station.await("STEP 2 of", 2);
        station.press('a');
        station.pushPods();
        station.await("IN 3\nStep 3: ", 5);
        station.press('b');
        station.await("STEP 3 of", 1);
        for (int i = 0; i < 80; i++) {
            assertTrue("nothing moves after B", robot.motorsOff());
            Thread.sleep(50);
        }
        assertTrue(saved().done(Step.PODS));
        assertFalse(saved().done(Step.OFFSETS));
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

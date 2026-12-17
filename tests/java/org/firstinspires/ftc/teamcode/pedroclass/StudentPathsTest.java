package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.Assert.*;

/** Uses the Autos that Gradle made from tests/students. tools/check.sh copies them to TeamCode/students first. */
public class StudentPathsTest {
    private static final String[] FIXTURES = {"default-1.5", "features-1.5", "settings-1.5", "legacy-endpoint-heading", "legacy-path-heading"};
    private static final double[][] NUDGES = {{0, 0}, {-0.5, 0}, {-1.5, 0}, {0.5, 0}, {0, 0.5}, {0, -0.5}};
    private static final File GENERATED = new File("build/generated/java/debugStudentAutos/org/firstinspires/ftc/teamcode");

    Tune tuneFile;
    private FakeRobot robot;
    private SafeFollower follower;
    private final List<String> messages = new ArrayList<>();

    @Before public void setUp() {
        robot = new FakeRobot();
        TunedRobot.testRobot = screen -> {
            Tune tune = tuneFile != null ? tuneFile : goodTune();
            follower = new SafeFollower(robot.pods(true, false, 3, -5), new Mecanum(robot.hardwareMap, tune.mecanumConfig()),
                    new Foresight(tune.foresightConfig()), messages::add);
            return new TunedRobot(follower, "TEST");
        };
    }

    @After public void tearDown() {
        TunedRobot.testRobot = null;
        Scheduler.reset();
    }

    /** About what the tuner finds for the pretend robot. */
    private static Tune goodTune() {
        Tune tune = new Tune("Robot 2");
        String[] numbers = {"headingLinear", "0.2", "headingQuadratic", "0.0", "headingKP", "3.6", "forwardVelocity", "60",
                "strafeVelocity", "45", "forwardLinear", "0.2", "forwardQuadratic", "0.0", "strafeLinear", "0.2",
                "strafeQuadratic", "0.0", "forwardPrimary", "0.35", "forwardSecondary", "0.12", "coast", "0.0167",
                "brake", "0.0133", "strafePrimary", "0.46", "strafeSecondary", "0.15"};
        for (Step step : Step.values()) {
            Map<String, String> values = TuneFileTest.sample(step);
            for (int i = 0; i < numbers.length; i += 2) if (values.containsKey(numbers[i])) values.put(numbers[i], numbers[i + 1]);
            tune.finish(step, values);
        }
        return tune;
    }

    private static Class<?> auto(String type) throws Exception {
        return Class.forName("org.firstinspires.ftc.teamcode.Student_" + type);
    }

    private static String file(String name) throws IOException {
        return new String(Files.readAllBytes(new File("students", name).toPath()), StandardCharsets.UTF_8);
    }

    /** tests/students has both a pasted export and a .pp.json for each shape, so one of them is called "Circle (2)". */
    private static String type(String shape, boolean pasted) throws Exception {
        String first = shape.replace(' ', '_');
        return LinearOpMode.class.isAssignableFrom(auto(first)) == pasted ? first : first + "_2";
    }

    @Test public void everyFileIsItsOwnAuto() throws Exception {
        TreeSet<String> names = new TreeSet<>();
        for (File file : GENERATED.listFiles()) {
            names.add(auto(file.getName().replaceAll("^Student_|\\.java$", "")).getAnnotation(Autonomous.class).name());
        }
        System.out.println("Autos: " + names);
        for (String name : new String[]{"Line", "Circle", "Triangle", "Circle (2)", "Broken"}) assertTrue(name, names.contains(name));
        assertEquals("one Auto for each file", new File("students").listFiles().length - 1, names.size());
    }

    // ---- The file reader against the Visualizer's own Java export

    /** Remembers every path and says it is finished at once. */
    private static class Recorder extends Follower {
        final List<Path> paths = new ArrayList<>();

        Recorder() {
            super(null, null, null);
        }

        @Override public void follow(Path path) {
            paths.add(path);
        }

        @Override public boolean atParametricEnd() {
            return true;
        }
    }

    private static Field field(Object object, String name) throws Exception {
        Field field = object.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    private static double angleBetween(double a, double b) {
        return Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)));
    }

    private static void same(String label, Pose expected, Pose actual) {
        assertEquals(label + " x", expected.x(), actual.x(), 0.002);
        assertEquals(label + " y", expected.y(), actual.y(), 0.002);
        assertEquals(label + " heading", 0, angleBetween(expected.heading(), actual.heading()), 0.002);
    }

    private static int compare(String label, PathFile parsed, String exportType) throws Exception {
        Object export = auto(exportType).getConstructor().newInstance();
        Recorder recorder = new Recorder();
        field(export, "follower").set(export, recorder);
        Scheduler.reset();
        Command routine = (Command) export.getClass().getMethod("autoRoutine").invoke(export);
        Scheduler.schedule(routine);
        long end = System.nanoTime() + 5_000_000_000L;
        while (Scheduler.isRunning(routine) && System.nanoTime() < end) Scheduler.execute();

        List<Path> paths = new ArrayList<>();
        for (PathFile.Item item : parsed.items) if (item.path != null) paths.add(item.path);
        assertTrue(recorder.paths.size() > 0);
        assertEquals(label, recorder.paths.size(), paths.size());
        same(label + " start", (Pose) field(export, "start").get(export), parsed.start);
        int points = 0;
        for (int i = 0; i < paths.size(); i++) {
            Path expected = recorder.paths.get(i);
            assertEquals(expected.getSegments().size(), paths.get(i).getSegments().size());
            for (int t = 0; t <= 200; t++, points++) {
                same(label + " path " + (i + 1) + " at " + t / 200.0, expected.get(t / 200.0), paths.get(i).get(t / 200.0));
            }
        }
        return points;
    }

    private static double sum(String pattern, String text) {
        double total = 0;
        Matcher matcher = Pattern.compile(pattern).matcher(text);
        while (matcher.find()) total += Double.parseDouble(matcher.group(1));
        return total;
    }

    @Test public void filesMatchTheVisualizersExport() throws Exception {
        for (String name : FIXTURES) {
            String file = "fixture-" + name + ".pp";
            String type = "fixture_" + name.replaceAll("[^A-Za-z0-9]", "_");
            PathFile parsed = PathFile.parse(file, file(file));
            int points = compare(name, parsed, type + "_export") + compare(name, parsed, type + "_sequence");
            double waits = 0;
            for (PathFile.Item item : parsed.items) waits += item.waitMs;
            double expected = sum("waitMs\\((\\d+)\\)", file("fixture-" + name + "-sequence.java"))
                    + sum("\"waitAfterMs\":\\s*(\\d+)", file(file))
                    + sum("\"waitAfter\":\\s*\\{[^}]*\"durationMs\":\\s*(\\d+)", file(file));
            System.out.println(name + ": " + points + " points match, waits " + waits + " ms, notes " + parsed.notes);
            assertEquals(name + " waits", expected, waits, 0);
        }
        for (String name : new String[]{"Line", "Circle", "Triangle", "Loop in one curve", "Loop almost closed"}) {
            PathFile parsed = PathFile.parse(name, file(name + ".pp.json"));
            compare(name, parsed, type(name, true));
            assertTrue(parsed.notes.toString(), parsed.notes.isEmpty());
        }
    }

    private static final String PATH = "{\"id\":\"a\",\"endPoint\":{\"x\":30,\"y\":0},\"heading\":{\"type\":\"constant\",\"degrees\":0}}";

    private static PathFile parse(String lines, String rest) {
        return PathFile.parse("Sam.pp.json", "{\"startPoint\":{\"x\":0,\"y\":0,\"headingDeg\":0},\"lines\":[" + lines + "]" + rest + "}");
    }

    private static void refused(String contains, String lines, String rest) {
        String message = assertThrows(IllegalArgumentException.class, () -> parse(lines, rest)).getMessage();
        assertTrue(message, message.contains("Sam.pp.json") && message.contains(contains));
    }

    @Test public void unsupportedThingsNameTheFileAndTheFeature() {
        refused("no paths", "", "");
        refused("\"marker\"", PATH, ",\"sequence\":[{\"kind\":\"path\",\"lineId\":\"a\"},{\"kind\":\"marker\"}]");
        refused("\"spline\"", PATH.replace("\"id\"", "\"kind\":\"spline\",\"id\""), "");
        refused("\"orbit\"", PATH.replace("constant", "orbit"), "");
        refused("same point", PATH.replace("30", "0"), "");
        refused("does not begin where", PATH + "," + PATH.replace("\"a\"", "\"b\"").replace("30", "60"),
                ",\"sequence\":[{\"kind\":\"path\",\"lineId\":\"b\"}]");
        for (String damaged : new String[]{"", "hello", "{", "[]", "{\"startPoint\":{\"x\":\"left\",\"y\":0},\"lines\":[{}]}", "{\"lines\":[]}"}) {
            String message = assertThrows(damaged, IllegalArgumentException.class, () -> PathFile.parse("Sam.pp.json", damaged)).getMessage();
            assertTrue(message, message.contains("Sam.pp.json"));
        }
        List<String> notes = parse(PATH.replace("\"id\"", "\"eventMarkers\":[1],\"id\""), ",\"variables\":{}").notes;
        assertEquals(notes.toString(), 2, notes.size());
        assertTrue(notes.toString(), notes.toString().contains("eventMarkers") && notes.toString().contains("variables"));
    }

    // ---- Driving

    private static class Travel {
        final List<Pose> poses = new ArrayList<>();
        double length;

        void add(Pose pose) {
            if (!poses.isEmpty()) length += pose.distance(poses.get(poses.size() - 1));
            poses.add(pose);
        }

        double closest(double x, double y) {
            double best = 1e9;
            for (Pose pose : poses) best = Math.min(best, pose.distance(new Pose(x, y, 0)));
            return best;
        }
    }

    private OpMode dropped(String type, String[] screen) throws Exception {
        Object real = auto(type).getConstructor().newInstance();
        Field file = PathFileAuto.class.getDeclaredField("file");
        Field asset = PathFileAuto.class.getDeclaredField("asset");
        file.setAccessible(true);
        asset.setAccessible(true);
        OpMode opMode = new PathFileAuto((String) file.get(real), (String) asset.get(real)) {
            @Override protected String readAsset(String name) throws IOException {
                File path = new File("build/generated/assets/debugStudentAutos/paths", name);
                return new String(Files.readAllBytes(path.toPath()), StandardCharsets.UTF_8);
            }
        };
        opMode.hardwareMap = robot.hardwareMap;
        opMode.telemetry = DriverStation.telemetry(new StringBuffer(), text -> screen[0] = text);
        opMode.init();
        opMode.init_loop();
        opMode.telemetry.update();
        assertTrue("nothing moves before Play", robot.motorsOff());
        return opMode;
    }

    @Test(timeout = 90_000) public void badFilesSayWhyAndTheGoodOnesStillDrive() throws Exception {
        String[] screen = {""};
        for (String[] bad : new String[][]{{"Broken", "Broken.pp.json is damaged"}, {"Class_only", "Class only.txt is not a full Java export"}}) {
            OpMode opMode = dropped(bad[0], screen);
            assertTrue(screen[0], screen[0].contains("THIS AUTO WILL NOT MOVE") && screen[0].contains(bad[1]));
            opMode.start();
            opMode.loop();
            opMode.stop();
            assertTrue(robot.motorsOff());
        }
        for (String shape : new String[]{"Circle", "Line"}) {
            OpMode opMode = dropped(type(shape, false), screen);
            assertTrue(screen[0], screen[0].contains("Put the robot at X"));
            Travel travel = new Travel();
            opMode.start();
            long end = System.nanoTime() + 25_000_000_000L;
            do {
                opMode.loop();
                opMode.telemetry.update();
                travel.add(follower.pose());
            } while (screen[0].contains("Driving...") && System.nanoTime() < end);
            opMode.stop();
            System.out.println("Dropped " + shape + ": " + screen[0].split("\n")[0] + " It drove " + Math.round(travel.length) + " in.");
            assertTrue(screen[0], screen[0].startsWith("DONE"));
            assertTrue(travel.length > (shape.equals("Circle") ? 100 : 30));
            assertTrue(robot.motorsOff());
        }
    }

    /** Runs a pasted export the way the SDK does. The nudge is a bump between Init and Play. */
    private Travel drive(String shape, double nudgeForward, double nudgeLeft) throws Exception {
        setUp(); // a fresh robot, because the SDK is what cuts the motors after Stop
        LinearOpMode opMode = (LinearOpMode) auto(type(shape, true)).getConstructor().newInstance();
        opMode.hardwareMap = robot.hardwareMap;
        opMode.gamepad1 = new Gamepad();
        opMode.telemetry = DriverStation.telemetry(new StringBuffer(), text -> { });
        Throwable[] crash = {null};
        Thread thread = new Thread(() -> {
            try {
                opMode.runOpMode();
            } catch (InterruptedException e) {
                // Stop was pressed.
            } catch (Throwable e) {
                crash[0] = e;
            }
        });
        thread.start();
        Thread.sleep(300);
        if (crash[0] != null) throw new AssertionError(crash[0]);
        assertTrue("nothing moves before Play", robot.motorsOff());
        robot.push(nudgeForward, nudgeLeft, 0);

        DriverStation.setFlag(opMode, "isStarted", true);
        Field field = LinearOpMode.class.getDeclaredField("runningNotifier");
        field.setAccessible(true);
        Object notifier = field.get(opMode);
        synchronized (notifier) {
            notifier.notifyAll();
        }
        Travel travel = new Travel();
        long started = System.nanoTime();
        long lastFollowing = started;
        while (System.nanoTime() - started < 40_000_000_000L && System.nanoTime() - lastFollowing < 700_000_000L) {
            Thread.sleep(5);
            travel.add(follower.pose());
            if (follower.following()) lastFollowing = System.nanoTime();
            if (crash[0] != null) throw new AssertionError(crash[0]);
        }
        DriverStation.setFlag(opMode, "stopRequested", true);
        thread.interrupt();
        thread.join(900);
        assertFalse("Stop works", thread.isAlive());
        System.out.printf("%s, nudged %.1f/%.1f: drove %.0f in in %.1f s, ended at %s%n", shape, nudgeForward, nudgeLeft,
                travel.length, (lastFollowing - started) / 1e9, SafeFollower.describe(follower.pose()));
        return travel;
    }

    private void endedAt(double x, double y) {
        assertTrue(follower.pose().toString(), follower.pose().distance(new Pose(x, y, 0)) < 3);
    }

    @Test(timeout = 60_000) public void pastedLineDrives() throws Exception {
        drive("Line", 0, 0);
        assertTrue(messages.toString(), messages.toString().contains("Put the robot at X 56.0, Y 8.0, facing 90 deg"));
        endedAt(56, 44);
    }

    @Test(timeout = 300_000) public void pastedCircleGoesAllTheWayAround() throws Exception {
        for (double[] nudge : NUDGES) {
            Travel travel = drive("Circle", nudge[0], nudge[1]);
            assertTrue("length " + travel.length, travel.length > 100);
            for (double[] point : new double[][]{{72, 90}, {54, 72}, {72, 54}}) assertTrue(travel.closest(point[0], point[1]) < 4);
            endedAt(90, 72);
        }
    }

    @Test(timeout = 300_000) public void pastedTriangleVisitsEveryCorner() throws Exception {
        for (double[] nudge : NUDGES) {
            Travel travel = drive("Triangle", nudge[0], nudge[1]);
            assertTrue("length " + travel.length, travel.length > 130);
            for (double[] point : new double[][]{{96, 48}, {72, 90}}) assertTrue(travel.closest(point[0], point[1]) < 5);
            endedAt(48, 48);
        }
    }

    @Test(timeout = 300_000) public void loopDrawnAsOneCurveDoesNotFinishAtOnce() throws Exception {
        for (String shape : new String[]{"Loop in one curve", "Loop almost closed"}) {
            for (double[] nudge : NUDGES) {
                Travel travel = drive(shape, nudge[0], nudge[1]);
                assertTrue("length " + travel.length, travel.length > 100);
                endedAt(72, 48);
            }
        }
    }

    @Test(timeout = 60_000) public void noTuneAndLostRobotsStop() throws Exception {
        TunedRobot.testRobot = screen -> new TunedRobot(null, "NONE. No saved tune yet.");
        LinearOpMode untuned = (LinearOpMode) auto(type("Line", true)).getConstructor().newInstance();
        untuned.hardwareMap = robot.hardwareMap;
        String message = assertThrows(IllegalStateException.class, untuned::runOpMode).getMessage();
        assertTrue(message, message.contains("NO TUNE YET"));

        setUp();
        LinearOpMode lost = (LinearOpMode) auto(type("Line", true)).getConstructor().newInstance();
        lost.hardwareMap = robot.hardwareMap;
        lost.telemetry = DriverStation.telemetry(new StringBuffer(), text -> { });
        DriverStation.setFlag(lost, "isStarted", true);
        new Thread(() -> {
            try {
                Thread.sleep(700);
            } catch (InterruptedException e) {
                return;
            }
            robot.push(0, 25, 0);
        }).start();
        message = assertThrows(IllegalStateException.class, lost::runOpMode).getMessage();
        assertTrue(message, message.contains("More than 18 in off the path"));
        assertTrue(robot.motorsOff());
    }
}

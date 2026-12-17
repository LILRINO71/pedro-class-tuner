package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.math.Pose;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.HashMap;
import java.util.Map;

import static org.junit.Assert.*;

public class TuneFileTest {
    @Rule public TemporaryFolder temp = new TemporaryFolder();

    static Map<String, String> sample(Step step) {
        Map<String, String> all = new HashMap<>();
        all.put("frontLeftName", "leftFront");
        all.put("frontRightName", "rightFront");
        all.put("backLeftName", "leftBack");
        all.put("backRightName", "rightBack");
        all.put("pinpointName", "pinpoint");
        all.put("frontLeftDirection", "REVERSE");
        all.put("frontRightDirection", "FORWARD");
        all.put("backLeftDirection", "REVERSE");
        all.put("backRightDirection", "FORWARD");
        all.put("xPodDirection", "REVERSED");
        all.put("yPodDirection", "FORWARD");
        all.put("xPodOffset", "2.187");
        all.put("yPodOffset", "-4.572");
        all.put("driveCheck", "ok");
        all.put("lineTest", "ok");
        all.put("headingLinear", "0.05642143125655298");
        all.put("headingQuadratic", "0.0063829525363003695");
        all.put("headingKP", "3.258721785960744");
        all.put("forwardVelocity", "72.72923108818539");
        all.put("strafeVelocity", "52.34323936525474");
        all.put("forwardDeceleration", "40.5");
        all.put("strafeDeceleration", "61.25");
        all.put("forwardLinear", "0.10605894992901523");
        all.put("forwardQuadratic", "0.0014663966976606565");
        all.put("strafeLinear", "0.08719146175596092");
        all.put("strafeQuadratic", "0.0013837064502458813");
        all.put("forwardPrimary", "0.3");
        all.put("forwardSecondary", "0.1");
        all.put("strafePrimary", "0.35");
        all.put("strafeSecondary", "0.12");
        all.put("coast", "0.010978350889324107");
        all.put("brake", "0.008731598255925491");
        all.keySet().retainAll(java.util.Arrays.asList(step.keys));
        return all;
    }

    static Tune through(String robot, Step last) {
        Tune tune = new Tune(robot);
        for (Step step : Step.values()) if (step.compareTo(last) <= 0) tune.finish(step, sample(step));
        return tune;
    }

    private static String text(File folder, String name) throws Exception {
        return new String(Files.readAllBytes(new File(folder, name).toPath()), StandardCharsets.UTF_8);
    }

    private static void text(File folder, String name, String text) throws Exception {
        Files.write(new File(folder, name).toPath(), text.getBytes(StandardCharsets.UTF_8));
    }

    @Test public void everyStepHasASampleAndRoundTrips() throws Exception {
        Tune tune = through("Robot 2", Step.LINE_TEST);
        tune.save(temp.getRoot());
        Tune.Loaded loaded = Tune.load(temp.getRoot(), "Robot 2");
        assertEquals(Tune.Status.OK, loaded.status);
        for (Step step : Step.values()) {
            assertTrue(step.name(), loaded.tune.done(step));
            for (String key : step.keys) assertEquals(tune.get(key), loaded.tune.get(key));
        }
        assertFalse(new File(temp.getRoot(), "tune.txt.tmp").exists());
    }

    @Test public void noFile() {
        assertEquals(Tune.Status.NONE, Tune.load(temp.getRoot(), "Robot 2").status);
        assertEquals(Tune.Status.NONE, Tune.load(new File(temp.getRoot(), "nowhere"), "Robot 2").status);
    }

    @Test public void halfFinishedTuneResumes() throws Exception {
        through("Robot 2", Step.HEADING_KP).save(temp.getRoot());
        Tune tune = Tune.load(temp.getRoot(), "Robot 2").tune;
        assertTrue(tune.done(Step.HEADING_KP));
        assertFalse(tune.done(Step.FORWARD_VELOCITY));
        assertFalse(tune.complete());
        assertNull(Step.FORWARD_VELOCITY.missing(tune));
        assertEquals(Step.FORWARD_VELOCITY, Step.FORWARD_DECELERATION.missing(tune));
        assertFalse(new File(temp.getRoot(), Tune.JAVA_FILE).exists());
    }

    @Test public void damagedFileUsesTheBackup() throws Exception {
        through("Robot 2", Step.PODS).save(temp.getRoot());
        through("Robot 2", Step.OFFSETS).save(temp.getRoot());
        String good = text(temp.getRoot(), Tune.FILE);
        String[] damaged = {"", "robot=Robot 2\n", good.substring(0, good.length() / 2), good.substring(0, good.length() - 3),
                good.replace("2.187", "9.187"), "\u0000\u0001garbage", good.replace("robot=Robot 2", "robot=Robot 3")};
        for (String text : damaged) {
            text(temp.getRoot(), Tune.FILE, text);
            Tune.Loaded loaded = Tune.load(temp.getRoot(), "Robot 2");
            assertEquals(Tune.Status.OK, loaded.status);
            assertTrue(loaded.message, loaded.message.contains("damaged"));
            assertTrue(loaded.tune.done(Step.PODS));
            assertFalse(loaded.tune.done(Step.OFFSETS));
        }
        // Saving after that must not overwrite the good backup with the damaged file.
        text(temp.getRoot(), Tune.FILE, "junk");
        through("Robot 2", Step.OFFSETS).save(temp.getRoot());
        assertTrue(text(temp.getRoot(), Tune.BACKUP).startsWith("robot=Robot 2"));
    }

    @Test public void powerLostBetweenTheTwoRenames() throws Exception {
        through("Robot 2", Step.OFFSETS).save(temp.getRoot());
        assertTrue(new File(temp.getRoot(), Tune.FILE).renameTo(new File(temp.getRoot(), Tune.BACKUP)));
        Tune.Loaded loaded = Tune.load(temp.getRoot(), "Robot 2");
        assertEquals(Tune.Status.OK, loaded.status);
        assertTrue(loaded.message, loaded.message.contains("missing"));
        assertTrue(loaded.tune.done(Step.OFFSETS));
    }

    @Test public void damagedWithNoBackupIsIgnored() throws Exception {
        text(temp.getRoot(), Tune.FILE, "junk");
        Tune.Loaded loaded = Tune.load(temp.getRoot(), "Robot 2");
        assertEquals(Tune.Status.DAMAGED, loaded.status);
        assertNull(loaded.tune);
        assertNotNull(TunedRobot.whyNotSaved(loaded, true));
    }

    @Test public void fileFromAnotherRobotIsNotUsed() throws Exception {
        through("Robot 1", Step.LINE_TEST).save(temp.getRoot());
        Tune.Loaded loaded = Tune.load(temp.getRoot(), "Robot 2");
        assertEquals(Tune.Status.OTHER_ROBOT, loaded.status);
        assertTrue(loaded.message.contains("Robot 1") && loaded.message.contains("Robot 2"));
        assertNotNull(TunedRobot.whyNotSaved(loaded, true));
    }

    @Test public void copiedThroughWindowsNotepadStillLoads() throws Exception {
        through("Robot 2", Step.LINE_TEST).save(temp.getRoot());
        text(temp.getRoot(), Tune.FILE, text(temp.getRoot(), Tune.FILE).replace("\n", "\r\n"));
        assertEquals("Saved tune loaded.", Tune.load(temp.getRoot(), "Robot 2").message);
    }

    @Test public void whichTuneIsUsed() throws Exception {
        through("Robot 2", Step.STRAFE_KP).save(temp.getRoot());
        assertNull(TunedRobot.whyNotSaved(Tune.load(temp.getRoot(), "Robot 2"), true));
        assertNotNull(TunedRobot.whyNotSaved(Tune.load(temp.getRoot(), "Robot 2"), false));
        through("Robot 2", Step.STRAFE_BRAKING).save(temp.getRoot());
        assertNotNull(TunedRobot.whyNotSaved(Tune.load(temp.getRoot(), "Robot 2"), true));
    }

    @Test public void redoClearsOnlyTheStepsThatUsedTheOldNumbers() {
        Tune tune = through("Robot 2", Step.LINE_TEST);
        tune.finish(Step.HEADING_KP, sample(Step.HEADING_KP));
        assertTrue("same numbers clear nothing", tune.done(Step.LINE_TEST));

        Map<String, String> changed = sample(Step.HEADING_KP);
        changed.put("headingKP", "2.0");
        tune.finish(Step.HEADING_KP, changed);
        assertTrue(tune.done(Step.HEADING_KP));
        assertTrue(tune.done(Step.FORWARD_VELOCITY));
        assertTrue(tune.done(Step.FORWARD_KP));
        assertFalse(tune.done(Step.STRAFE_VELOCITY));
        assertFalse(tune.done(Step.STRAFE_DECELERATION));
        assertFalse(tune.done(Step.FORWARD_BRAKING));
        assertFalse(tune.done(Step.LINE_TEST));
    }

    @Test public void namesThatCantBeSavedAreRefused() {
        for (String bad : new String[]{"", "a\"b", "a\\b", "a\nb"}) {
            Map<String, String> result = sample(Step.MOTORS);
            result.put("frontLeftName", bad);
            assertThrows(bad, IllegalStateException.class, () -> new Tune("Robot 2").finish(Step.MOTORS, result));
        }
        Map<String, String> result = sample(Step.MOTORS);
        result.put("frontLeftName", "left front = 1");
        new Tune("Robot 2").finish(Step.MOTORS, result);
    }

    @Test public void onlySafeStepsStartByThemselves() {
        Step[] steps = Step.values();
        java.util.Set<Step> alone = java.util.EnumSet.noneOf(Step.class);
        java.util.Set<Step> aloneAfterMoving = java.util.EnumSet.noneOf(Step.class);
        for (int i = 1; i < steps.length; i++) {
            if (steps[i].canFollow(steps[i - 1], steps[i - 1].defaultDistance(), Pose.zero())) alone.add(steps[i]);
            if (steps[i].canFollow(steps[i - 1], steps[i - 1].defaultDistance(), new Pose(60, 60, 0))) aloneAfterMoving.add(steps[i]);
        }
        assertEquals(java.util.EnumSet.of(Step.OFFSETS, Step.DRIVE_CHECK, Step.HEADING_BRAKING, Step.HEADING_KP), aloneAfterMoving);
        assertEquals(java.util.EnumSet.of(Step.OFFSETS, Step.DRIVE_CHECK, Step.HEADING_BRAKING, Step.HEADING_KP,
                Step.FORWARD_DECELERATION, Step.FORWARD_KP, Step.STRAFE_DECELERATION, Step.STRAFE_KP), alone);
    }

    @Test public void stepsOnlyContinueInsideTheClearedFloor() {
        Pose[] fine = {new Pose(11, 2, 0.1), new Pose(-3, 0, 6.2)};
        Pose[] not = {new Pose(26, 0, 0), new Pose(-8, 0, 0),
                new Pose(0, 8, 0), new Pose(0, 0, 0.3), null};
        for (Pose pose : fine) assertTrue(Step.FORWARD_KP.canFollow(Step.FORWARD_BRAKING, 36, pose));
        for (Pose pose : not) assertFalse(Step.FORWARD_KP.canFollow(Step.FORWARD_BRAKING, 36, pose));
        // A shorter distance means less floor was cleared.
        assertFalse(Step.FORWARD_KP.canFollow(Step.FORWARD_BRAKING, 20, fine[0]));
        assertTrue(Step.STRAFE_KP.canFollow(Step.STRAFE_BRAKING, 36, new Pose(2, 11, 0)));
    }

    @Test public void badNumbersAreRefused() {
        Tune tune = through("Robot 2", Step.DRIVE_CHECK);
        for (String bad : new String[]{"NaN", "Infinity", "-1.0", "0.0", "5.1", "abc"}) {
            Map<String, String> result = new HashMap<>();
            result.put("headingKP", bad);
            assertThrows(bad, IllegalStateException.class, () -> tune.finish(Step.HEADING_KP, result));
        }
        assertFalse(tune.done(Step.HEADING_KP));
    }

    @Test public void startingOverKeepsTheOldFile() throws Exception {
        through("Robot 2", Step.LINE_TEST).save(temp.getRoot());
        String before = text(temp.getRoot(), Tune.FILE);
        Tune.setAside(temp.getRoot());
        assertEquals(Tune.Status.NONE, Tune.load(temp.getRoot(), "Robot 2").status);
        assertEquals(before, text(temp.getRoot(), "old-tune.txt"));
        assertFalse(new File(temp.getRoot(), Tune.JAVA_FILE).exists());
    }

    /** GeneratedConstants.java is compiled with the tests, so the Java we hand out really compiles. */
    @Test public void generatedJavaMatchesTheCompiledCopy() throws Exception {
        Tune tune = through("Robot 2", Step.LINE_TEST);
        tune.save(temp.getRoot());
        assertEquals(tune.toJava(), text(temp.getRoot(), Tune.JAVA_FILE));
        String compiled = new String(Files.readAllBytes(new File(
                "src/test/java/org/firstinspires/ftc/teamcode/pedro/GeneratedConstants.java").toPath()), StandardCharsets.UTF_8);
        assertEquals(compiled.replace("\r", ""), tune.toJava().replace("class Constants", "class GeneratedConstants"));
    }

    /** The saved file and the pasted Java must drive the robot the same way. */
    @Test public void generatedJavaHasTheSameNumbersAsTheFile() {
        com.pedropathing.algorithm.ForesightConfig file = through("Robot 2", Step.LINE_TEST).foresightConfig();
        com.pedropathing.algorithm.ForesightConfig java = org.firstinspires.ftc.teamcode.pedro.GeneratedConstants.foresightConfig;
        for (double error : new double[]{0.5, 2, 4, -1, -6}) {
            assertEquals(java.forwardTranslational.get().calculate(0, error), file.forwardTranslational.get().calculate(0, error), 0);
            assertEquals(java.strafeTranslational.get().calculate(0, error), file.strafeTranslational.get().calculate(0, error), 0);
            assertEquals(java.headingFeedback.get().calculate(0, error), file.headingFeedback.get().calculate(0, error), 0);
        }
        assertEquals(java.linearBrakeCoefficients.get().toString(), file.linearBrakeCoefficients.get().toString());
        assertEquals(java.quadraticBrakeCoefficients.get().toString(), file.quadraticBrakeCoefficients.get().toString());
        assertEquals(java.headingBrakeCoefficients.get().x(), file.headingBrakeCoefficients.get().x(), 0);
        assertEquals(java.headingBrakeCoefficients.get().y(), file.headingBrakeCoefficients.get().y(), 0);
        assertEquals(java.maxAchievableForwardVelocity.get(), file.maxAchievableForwardVelocity.get());
        assertEquals(java.maxAchievableStrafeVelocity.get(), file.maxAchievableStrafeVelocity.get());
        assertEquals(java.naturalForwardDeceleration.get(), file.naturalForwardDeceleration.get());
        assertEquals(java.naturalStrafeDeceleration.get(), file.naturalStrafeDeceleration.get());
    }
}

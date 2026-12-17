package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.zip.CRC32;

public class Tune {
    public static final String FILE = "tune.txt";
    public static final String BACKUP = "tune-backup.txt";
    public static final String JAVA_FILE = "Constants.java";

    private static final List<String> MOTOR_DIRECTIONS = Arrays.asList("FORWARD", "REVERSE");
    private static final List<String> POD_DIRECTIONS = Arrays.asList("FORWARD", "REVERSED");

    public final String robot;
    private final Map<String, String> values = new TreeMap<>();

    public Tune(String robot) {
        this.robot = robot.trim();
    }

    public Tune renamed(String newName) {
        Tune tune = new Tune(newName);
        tune.values.putAll(values);
        return tune;
    }

    public String get(String key) {
        String value = values.get(key);
        if (value == null) throw new IllegalStateException("The tune has no " + key + " yet.");
        return value;
    }

    public double number(String key) {
        return Double.parseDouble(get(key));
    }

    public boolean done(Step step) {
        return values.keySet().containsAll(Arrays.asList(step.keys));
    }

    public boolean complete() {
        return Step.LINE_TEST.missing(this) == null;
    }

    public void finish(Step step, Map<String, String> results) {
        boolean changed = false;
        for (String key : step.keys) {
            String value = results.get(key);
            String problem = problem(key, value);
            if (problem != null) throw new IllegalStateException(problem);
            if (!value.equals(values.get(key))) changed = true;
        }
        if (!changed) return;
        for (Step later : step.dependents()) {
            for (String key : later.keys) values.remove(key);
        }
        for (String key : step.keys) values.put(key, results.get(key));
    }

    static String problem(String key, String value) {
        if (value == null) return key + " is missing.";
        if (key.endsWith("Name")) {
            return value.isEmpty() || value.matches("(?s).*[\"\\\\\\n\\r].*")
                    ? "The name " + value + " can't be used. Change it in the robot configuration." : null;
        }
        if (key.endsWith("Direction")) {
            boolean known = (key.contains("Pod") ? POD_DIRECTIONS : MOTOR_DIRECTIONS).contains(value);
            return known ? null : key + " = " + value + " is not a direction.";
        }
        if (key.equals("driveCheck") || key.equals("lineTest")) {
            return value.equals("ok") ? null : key + " did not pass.";
        }
        double number;
        try {
            number = Double.parseDouble(value);
        } catch (NumberFormatException e) {
            return key + " = " + value + " is not a number.";
        }
        if (Double.isNaN(number) || Double.isInfinite(number)) return key + " = " + value + " can't be used.";
        if (key.endsWith("PodOffset")) {
            return Math.abs(number) <= 24 ? null : key + " is over 24 inches. Check the pods.";
        }
        boolean gain = key.equals("headingKP") || key.endsWith("Primary") || key.endsWith("Secondary");
        boolean positive = gain || key.endsWith("Velocity") || key.endsWith("Deceleration");
        if (number < 0 || (positive && number == 0)) return key + " = " + value + " can't be used.";
        if (gain && number > (key.equals("headingKP") ? 5 : 3)) {
            return key + " = " + value + " is too high. Redo the drive check, then this step.";
        }
        return null;
    }

    public enum Status { OK, NONE, DAMAGED, OTHER_ROBOT }

    public static class Loaded {
        public final Status status;
        public final String message;
        public final Tune tune;

        Loaded(Status status, String message, Tune tune) {
            this.status = status;
            this.message = message;
            this.tune = tune;
        }
    }

    public void save(File folder) throws IOException {
        folder.mkdirs();
        File file = new File(folder, FILE);
        File temp = new File(folder, FILE + ".tmp");
        write(temp, toText());
        if (read(file) != null) replace(file, new File(folder, BACKUP));
        replace(temp, file);
        if (complete()) write(new File(folder, JAVA_FILE), toJava());
        else new File(folder, JAVA_FILE).delete();
    }

    public static Loaded load(File folder, String robot) {
        File file = new File(folder, FILE);
        File backup = new File(folder, BACKUP);
        Tune tune = read(file);
        String message = "Saved tune loaded.";
        if (tune == null && backup.exists()) {
            tune = read(backup);
            message = (file.exists() ? "tune.txt is damaged." : "tune.txt is missing.")
                    + " Using the backup, which is one step older.";
        }
        if (tune == null) {
            if (!file.exists() && !backup.exists()) return new Loaded(Status.NONE, "No saved tune yet.", null);
            return new Loaded(Status.DAMAGED, "The saved tune is damaged and was ignored.", null);
        }
        if (!tune.robot.equals(robot.trim())) {
            return new Loaded(Status.OTHER_ROBOT, "The saved tune is for \"" + tune.robot
                    + "\" but this robot is \"" + robot.trim() + "\". It was not used.", tune);
        }
        return new Loaded(Status.OK, message, tune);
    }

    public static void setAside(File folder) throws IOException {
        for (String name : new String[]{FILE, BACKUP}) {
            File file = new File(folder, name);
            if (file.exists()) replace(file, new File(folder, "old-" + name));
        }
        new File(folder, JAVA_FILE).delete();
    }

    private String toText() {
        StringBuilder text = new StringBuilder("robot=" + robot + "\n");
        for (Map.Entry<String, String> entry : values.entrySet()) {
            text.append(entry.getKey()).append('=').append(entry.getValue()).append('\n');
        }
        return text + "check=" + check(text.toString()) + "\n";
    }

    private static Tune read(File file) {
        try (InputStream in = new FileInputStream(file)) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[4096];
            for (int n; (n = in.read(buffer)) > 0; ) bytes.write(buffer, 0, n);
            String text = new String(bytes.toByteArray(), StandardCharsets.UTF_8).replace("\r", "");

            int end = text.lastIndexOf("check=");
            if (!text.startsWith("robot=") || end < 0) return null;
            String body = text.substring(0, end);
            if (!text.substring(end + 6).trim().equals(check(body))) return null;

            String[] lines = body.split("\n");
            Tune tune = new Tune(lines[0].substring(6));
            for (int i = 1; i < lines.length; i++) {
                int split = lines[i].indexOf('=');
                String key = lines[i].substring(0, split);
                String value = lines[i].substring(split + 1);
                if (problem(key, value) != null) return null;
                tune.values.put(key, value);
            }
            return tune;
        } catch (IOException | RuntimeException e) {
            return null;
        }
    }

    private static String check(String text) {
        CRC32 crc = new CRC32();
        crc.update(text.getBytes(StandardCharsets.UTF_8));
        return Long.toHexString(crc.getValue());
    }

    private static void write(File file, String text) throws IOException {
        try (FileOutputStream out = new FileOutputStream(file)) {
            out.write(text.getBytes(StandardCharsets.UTF_8));
            out.getFD().sync();
        }
    }

    private static void replace(File from, File to) throws IOException {
        if (from.renameTo(to)) return;
        to.delete();
        if (!from.renameTo(to)) throw new IOException("Could not write " + to);
    }

    public MecanumConfig mecanumConfig() {
        return new MecanumConfig(c -> {
            c.frontLeftName.set(get("frontLeftName"));
            c.frontRightName.set(get("frontRightName"));
            c.backLeftName.set(get("backLeftName"));
            c.backRightName.set(get("backRightName"));
            c.frontLeftDirection.set(Direction.valueOf(get("frontLeftDirection")));
            c.frontRightDirection.set(Direction.valueOf(get("frontRightDirection")));
            c.backLeftDirection.set(Direction.valueOf(get("backLeftDirection")));
            c.backRightDirection.set(Direction.valueOf(get("backRightDirection")));
            c.manualBrakeMode.set(true);
        });
    }

    public PinpointConfig pinpointConfig(String name, boolean useDirections, boolean useOffsets) {
        return new PinpointConfig(c -> {
            c.name.set(name);
            c.podType.set(RobotSetup.POD_TYPE);
            c.xPodDirection.set(useDirections ? EncoderDirection.valueOf(get("xPodDirection")) : EncoderDirection.FORWARD);
            c.yPodDirection.set(useDirections ? EncoderDirection.valueOf(get("yPodDirection")) : EncoderDirection.FORWARD);
            c.xPodOffset.set(useOffsets ? number("xPodOffset") : 0.0);
            c.yPodOffset.set(useOffsets ? number("yPodOffset") : 0.0);
        });
    }

    public ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            c.forwardTranslational.set(Controller.piecewise(Controller.proportional(number("forwardSecondary")))
                    .put(2.5, Controller.proportional(number("forwardPrimary"))));
            c.strafeTranslational.set(Controller.piecewise(Controller.proportional(number("strafeSecondary")))
                    .put(2.5, Controller.proportional(number("strafePrimary"))));
            c.coast.set(Controller.proportionalFeedforward(number("coast")));
            c.brake.set(Controller.proportionalFeedforward(number("brake")));
            c.headingFeedback.set(Controller.proportional(number("headingKP")));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(number("headingLinear"), number("headingQuadratic")));
            c.linearBrakeCoefficients.set(Matrix.diag(number("forwardLinear"), number("strafeLinear")));
            c.quadraticBrakeCoefficients.set(Matrix.diag(number("forwardQuadratic"), number("strafeQuadratic")));
            c.maxAchievableForwardVelocity.set(number("forwardVelocity"));
            c.maxAchievableStrafeVelocity.set(number("strafeVelocity"));
            c.naturalForwardDeceleration.set(number("forwardDeceleration"));
            c.naturalStrafeDeceleration.set(number("strafeDeceleration"));
        });
    }

    public String toJava() {
        return "package org.firstinspires.ftc.teamcode.pedro;\n\n"
                + "import com.pedropathing.algorithm.Foresight;\n"
                + "import com.pedropathing.algorithm.ForesightConfig;\n"
                + "import com.pedropathing.controllers.Controller;\n"
                + "import com.pedropathing.follower.Follower;\n"
                + "import com.pedropathing.math.Matrix;\n"
                + "import com.pedropathing.math.Vector2D;\n"
                + "import com.pedropathing.revhub.drivetrains.Mecanum;\n"
                + "import com.pedropathing.revhub.drivetrains.MecanumConfig;\n"
                + "import com.pedropathing.revhub.localizers.PinpointConfig;\n"
                + "import com.pedropathing.revhub.localizers.PinpointLocalizer;\n"
                + "import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;\n"
                + "import com.qualcomm.robotcore.hardware.DcMotorSimple;\n"
                + "import com.qualcomm.robotcore.hardware.HardwareMap;\n\n"
                + "// Tune for " + robot + "\n"
                + "public class Constants {\n"
                + "    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {\n"
                + "        c.frontLeftName.set(\"" + get("frontLeftName") + "\");\n"
                + "        c.frontRightName.set(\"" + get("frontRightName") + "\");\n"
                + "        c.backLeftName.set(\"" + get("backLeftName") + "\");\n"
                + "        c.backRightName.set(\"" + get("backRightName") + "\");\n"
                + "        c.frontLeftDirection.set(DcMotorSimple.Direction." + get("frontLeftDirection") + ");\n"
                + "        c.frontRightDirection.set(DcMotorSimple.Direction." + get("frontRightDirection") + ");\n"
                + "        c.backLeftDirection.set(DcMotorSimple.Direction." + get("backLeftDirection") + ");\n"
                + "        c.backRightDirection.set(DcMotorSimple.Direction." + get("backRightDirection") + ");\n"
                + "        c.manualBrakeMode.set(true);\n"
                + "    });\n\n"
                + "    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {\n"
                + "        c.name.set(\"" + get("pinpointName") + "\");\n"
                + "        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods." + RobotSetup.POD_TYPE + ");\n"
                + "        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + get("xPodDirection") + ");\n"
                + "        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection." + get("yPodDirection") + ");\n"
                + "        c.xPodOffset.set(" + get("xPodOffset") + ");\n"
                + "        c.yPodOffset.set(" + get("yPodOffset") + ");\n"
                + "    });\n\n"
                + "    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {\n"
                + "        Controller primaryTranslationalForward = Controller.proportional(" + get("forwardPrimary") + ");\n"
                + "        Controller secondaryTranslationalForward = Controller.proportional(" + get("forwardSecondary") + ");\n"
                + "        Controller primaryTranslationalLateral = Controller.proportional(" + get("strafePrimary") + ");\n"
                + "        Controller secondaryTranslationalLateral = Controller.proportional(" + get("strafeSecondary") + ");\n\n"
                + "        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));\n"
                + "        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));\n\n"
                + "        c.coast.set(Controller.proportionalFeedforward(" + get("coast") + "));\n"
                + "        c.brake.set(Controller.proportionalFeedforward(" + get("brake") + "));\n\n"
                + "        c.headingFeedback.set(Controller.proportional(" + get("headingKP") + "));\n"
                + "        c.headingBrakeCoefficients.set(Vector2D.cartesian(" + get("headingLinear") + ", " + get("headingQuadratic") + "));\n\n"
                + "        c.linearBrakeCoefficients.set(Matrix.diag(" + get("forwardLinear") + ", " + get("strafeLinear") + "));\n"
                + "        c.quadraticBrakeCoefficients.set(Matrix.diag(" + get("forwardQuadratic") + ", " + get("strafeQuadratic") + "));\n\n"
                + "        c.maxAchievableForwardVelocity.set(" + get("forwardVelocity") + ");\n"
                + "        c.maxAchievableStrafeVelocity.set(" + get("strafeVelocity") + ");\n"
                + "        c.naturalForwardDeceleration.set(" + get("forwardDeceleration") + ");\n"
                + "        c.naturalStrafeDeceleration.set(" + get("strafeDeceleration") + ");\n"
                + "    });\n\n"
                + "    public static Follower create(HardwareMap h) {\n"
                + "        return new Follower(new PinpointLocalizer(h, localizerConfig), new Mecanum(h, drivetrainConfig), new Foresight(foresightConfig));\n"
                + "    }\n"
                + "}\n";
    }
}

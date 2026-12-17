package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/** The part every student path shares. Nothing here needs changing. Copy paths/MyPath.java instead. */
public abstract class StudentPath extends OpMode {
    private static final double MAX_INCHES_OFF_PATH = 18;

    /** Where the robot sits when you press Play. */
    protected abstract Pose startPose();

    /** The whole path. It has to begin at startPose(). */
    protected abstract Path buildPath();

    /** The robot gives up after this many seconds. */
    protected double maxSeconds() {
        return 20;
    }

    /** x = inches forward, y = inches left, heading = degrees (turning left is positive). */
    protected static Pose at(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    /** The tests replace this with a pretend robot. */
    protected TunedRobot makeRobot() {
        return TunedRobot.create(hardwareMap);
    }

    private final ElapsedTime timer = new ElapsedTime();
    private Path path;
    private Follower follower;
    private String source;
    private String battery;
    private String floor;
    /** null while the robot is still driving. */
    private String result;

    @Override
    public void init() {
        path = buildPath();
        if (path.get(0).distance(startPose()) > 1) {
            throw new IllegalStateException("The first point of your path must be the same as startPose().");
        }
        floor = floor(startPose(), path);
        battery = TunedRobot.batteryText(TunedRobot.battery(hardwareMap));
        TunedRobot robot = makeRobot();
        follower = robot.follower;
        source = robot.source;
    }

    @Override
    public void init_loop() {
        if (follower == null) telemetry.addLine("NO TUNE YET, so the robot will not move. Run the \"Pedro Tuner\" TeleOp first.");
        else telemetry.addLine("Put the robot at its start, hold it still, then press Play.");
        telemetry.addData("Tune", source);
        telemetry.addData("Clear floor", floor);
        telemetry.addData("Battery", battery);
    }

    @Override
    public void start() {
        timer.reset();
        if (follower == null) {
            result = "NO TUNE YET. Run the \"Pedro Tuner\" TeleOp first.";
            return;
        }
        follower.setPose(startPose());
        follower.follow(path);
    }

    @Override
    public void loop() {
        if (result == null) {
            follower.update();
            Pose pose = follower.pose();
            boolean lost = Double.isNaN(pose.x() + pose.y() + pose.heading())
                    || follower.mode() == Follower.Mode.FOLLOW && follower.closestPose().distance(pose) > MAX_INCHES_OFF_PATH;
            if (lost) finish("STOPPED: more than 18 in off the path. Check the start spot, the wheels and the tune.");
            else if (timer.seconds() > maxSeconds()) finish("STOPPED: took longer than " + (int) maxSeconds() + " seconds.");
            else if (!follower.isBusy()) {
                finish(String.format(Locale.US, "DONE in %.1f s, %.1f in from the target.",
                        timer.seconds(), pose.distance(path.endPose())));
            }
        }
        telemetry.addLine(result == null ? "Driving..." : result);
        telemetry.addData("Tune", source);
        if (follower != null) {
            Pose pose = follower.pose();
            telemetry.addLine(String.format(Locale.US, "X %.1f   Y %.1f   heading %.0f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        }
    }

    private void finish(String message) {
        follower.stop();
        follower.update();
        result = message;
    }

    /** How far the path goes in each direction, as seen from the robot's start. */
    static String floor(Pose start, Path path) {
        double ahead = 0, behind = 0, left = 0, right = 0;
        double cos = Math.cos(start.heading());
        double sin = Math.sin(start.heading());
        for (int i = 0; i <= 100; i++) {
            Pose point = path.get(i / 100.0);
            double x = point.x() - start.x();
            double y = point.y() - start.y();
            double forward = x * cos + y * sin;
            double sideways = -x * sin + y * cos;
            ahead = Math.max(ahead, forward);
            behind = Math.max(behind, -forward);
            left = Math.max(left, sideways);
            right = Math.max(right, -sideways);
        }
        return String.format(Locale.US, "%.0f in ahead, %.0f behind, %.0f left, %.0f right, plus 2 ft on every side",
                ahead, behind, left, right);
    }
}

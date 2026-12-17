package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.procedures.OfficialSteps;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

// Drives five short paths with the saved tune and says how close each one got. It is a TeleOp so that B can stop it.
@TeleOp(name = "Path Test", group = "Pedro class")
public class PathTest extends LinearOpMode {
    static final double MAX_MISS_INCHES = 3;
    static final double MAX_MISS_DEGREES = 5;
    private static final double SETTLE_SECONDS = 0.5;

    private String results = "";

    // X is forward and Y is left, in inches from where the robot starts. It ends where it started.
    static Map<String, Path> paths() {
        double left90 = Math.toRadians(90);
        Map<String, Path> paths = new LinkedHashMap<>();
        paths.put("Forward", line(new Pose(0, 0), new Pose(24, 0)).constant(0));
        paths.put("Slide left", line(new Pose(24, 0), new Pose(24, 24)).constant(0));
        paths.put("Curve + turn left", curve(new Pose(24, 24), new Pose(0, 24), new Pose(0, 0)).linear(0, left90));
        paths.put("Line + turn right", line(new Pose(0, 0), new Pose(24, 0)).linear(left90, 0));
        paths.put("Back to start", line(new Pose(24, 0), new Pose(0, 0)).constant(0));
        return paths;
    }

    @Override
    public void runOpMode() {
        telemetry.addLine("HOLD THE ROBOT STILL. Getting the Pinpoint ready...");
        telemetry.update();
        TunedRobot robot = TunedRobot.create(hardwareMap, text -> { });
        if (robot.follower == null) {
            while (!isStopRequested()) {
                telemetry.addLine("NO TUNE YET. Finish the \"Pedro Tuner\" TeleOp first.");
                telemetry.addLine(robot.source);
                telemetry.update();
                sleep(50);
            }
            return;
        }
        showReady(robot);
        waitForStart();

        while (!isStopRequested()) {
            showReady(robot);
            sleep(20);
            if (!gamepad1.aWasPressed() || !countdown()) continue;
            results = "";
            try {
                drive(robot.follower);
            } catch (IllegalStateException e) {
                if (isStopRequested()) return;
                RobotLog.ee("PedroClass", e, "Path Test stopped");
                results += e.getMessage() + "\n";
            } finally {
                robot.follower.stop();
                robot.follower.drivetrain.stop(true);
            }
        }
    }

    private void showReady(TunedRobot robot) {
        if (!results.isEmpty()) telemetry.addLine(results);
        telemetry.addLine("PATH TEST. Mark the robot's spot with tape. It should end on the same spot.");
        telemetry.addLine("Clear floor: 5 ft ahead, 5 ft to the left, 3 ft on the other sides.");
        telemetry.addLine("Press Play, then A = drive. B or Stop stops it.");
        telemetry.addData("Tune", robot.source);
        telemetry.addData("Battery", TunedRobot.batteryText(TunedRobot.battery(hardwareMap)));
        telemetry.update();
    }

    private boolean countdown() {
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < 3) {
            if (isStopRequested() || gamepad1.b) return false;
            telemetry.addLine("STAND CLEAR. IT MOVES BY ITSELF IN " + (3 - (int) timer.seconds()));
            telemetry.addLine("B = wait");
            telemetry.update();
            sleep(20);
        }
        return true;
    }

    private void drive(Follower follower) {
        OfficialSteps.zeroPose(follower.localizer);
        boolean allGood = true;
        for (Map.Entry<String, Path> entry : paths().entrySet()) {
            Path path = entry.getValue();
            follower.follow(path);
            do {
                update(follower, entry.getKey());
            } while (follower.isBusy());
            ElapsedTime settle = new ElapsedTime();
            while (settle.seconds() < SETTLE_SECONDS) update(follower, entry.getKey());

            Pose end = follower.pose();
            double inches = end.distance(path.endPose());
            double turn = end.heading() - path.endPose().heading();
            double degrees = Math.abs(Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn))));
            boolean good = inches <= MAX_MISS_INCHES && degrees <= MAX_MISS_DEGREES;
            allGood &= good;
            String result = String.format(Locale.US, "%s %s: %.1f in, %.0f deg off",
                    good ? "GOOD" : "BAD ", entry.getKey(), inches, degrees);
            RobotLog.ii("PedroClass", "Path Test: " + result);
            results += result + "\n";
        }
        results += allGood ? "ALL PATHS GOOD. Now check the tape.\n"
                : "SOME PATHS MISSED. Charge the battery, then redo the braking and kP steps.\n";
    }

    private void update(Follower follower, String name) {
        if (isStopRequested()) throw new IllegalStateException("Stop was pressed.");
        if (gamepad1.b) throw new IllegalStateException("You stopped it with B.");
        follower.update();
        telemetry.addLine(results + "Driving: " + name);
        telemetry.addLine(SafeFollower.describe(follower.pose()));
        telemetry.update();
    }
}

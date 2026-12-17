package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.procedures.OfficialSteps;

import java.util.Locale;

// Holds one spot with the saved tune. Push the robot a little and it should come back.
@TeleOp(name = "Hold Test", group = "Pedro class")
public class HoldTest extends LinearOpMode {
    static final double MAX_PUSH_INCHES = 12;
    static final double MAX_PUSH_DEGREES = 45;

    private String message = "";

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
            if (!gamepad1.aWasPressed()) continue;
            try {
                hold(robot.follower);
            } catch (IllegalStateException e) {
                if (isStopRequested()) return;
                message = e.getMessage();
                RobotLog.ii("PedroClass", "Hold Test ended: " + message);
            } finally {
                robot.follower.stop();
                robot.follower.drivetrain.stop(true);
            }
        }
    }

    private void showReady(TunedRobot robot) {
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addLine("HOLD TEST. Robot on the floor, 3 ft clear on every side.");
        telemetry.addLine("Press Play, then A = hold this spot. B or Stop lets go.");
        telemetry.addData("Tune", robot.source);
        telemetry.addData("Battery", TunedRobot.batteryText(TunedRobot.battery(hardwareMap)));
        telemetry.update();
    }

    private void hold(Follower follower) {
        OfficialSteps.zeroPose(follower.localizer);
        follower.hold(Pose.zero());
        double furthest = 0;
        while (true) {
            if (isStopRequested()) throw new IllegalStateException("Stop was pressed.");
            if (gamepad1.b) throw new IllegalStateException("You let go with B.");
            follower.update();
            Pose pose = follower.pose();
            double inches = pose.distance(Pose.zero());
            double degrees = Math.toDegrees(Math.atan2(Math.sin(pose.heading()), Math.cos(pose.heading())));
            furthest = Math.max(furthest, inches);
            if (inches > MAX_PUSH_INCHES || Math.abs(degrees) > MAX_PUSH_DEGREES) {
                throw new IllegalStateException(String.format(Locale.US,
                        "It let go: %.0f in and %.0f deg away is too far. Push less, or check the tune.", inches, degrees));
            }
            telemetry.addLine("HOLDING. Push the frame 3 to 6 in, then let go. Keep fingers and feet off the wheels.");
            telemetry.addLine(String.format(Locale.US, "%s  %.1f in and %.0f deg from the spot",
                    inches <= 1.5 && Math.abs(degrees) <= 5 ? "ON THE SPOT" : "AWAY", inches, degrees));
            telemetry.addLine(String.format(Locale.US, "Furthest push: %.1f in", furthest));
            telemetry.addLine("B or Stop = let go");
            telemetry.update();
        }
    }
}

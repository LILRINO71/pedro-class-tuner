package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedro.procedures.OfficialSteps;

import java.util.Locale;

// Holds the spot where it was when Play was pressed, until B or Stop. Push the robot and it should come back.
// It only quits by itself if the robot is 4 ft away, because then it is driving off, not being pushed.
@TeleOp(name = "Hold Test", group = "Pedro class")
public class HoldTest extends LinearOpMode {
    static final double RUNAWAY_INCHES = 48;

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
            try {
                message = hold(robot.follower);
                RobotLog.ii("PedroClass", "Hold Test ended: " + message);
            } finally {
                robot.follower.stop();
                robot.follower.drivetrain.stop(true);
            }
            gamepad1.aWasPressed();
            while (!isStopRequested() && !gamepad1.aWasPressed()) {
                showReady(robot);
                sleep(20);
            }
        }
    }

    private void showReady(TunedRobot robot) {
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addLine("HOLD TEST. Robot on the floor, 4 ft clear on every side.");
        telemetry.addLine("Play or A = hold this spot. B or Stop lets go.");
        telemetry.addData("Tune", robot.source);
        telemetry.addData("Battery", TunedRobot.batteryText(TunedRobot.battery(hardwareMap)));
        telemetry.update();
    }

    // Returns why it let go.
    private String hold(Follower follower) {
        boolean holding = false;
        boolean zeroed = false;
        double furthest = 0;
        ElapsedTime logTimer = new ElapsedTime();
        while (!isStopRequested()) {
            if (gamepad1.b) return "You let go with B.";
            try {
                if (!zeroed) OfficialSteps.zeroPose(follower.localizer);
                zeroed = true;
                if (!holding) follower.hold(Pose.zero());
                holding = true;
                follower.update();
            } catch (IllegalStateException e) {
                // Without a position it can't steer, so the motors stay off until the Pinpoint is back.
                if (holding) RobotLog.ee("PedroClass", e, "Hold Test lost its position");
                holding = false;
                follower.stop();
                follower.drivetrain.stop(true);
                telemetry.addLine("WAITING FOR THE PINPOINT. It holds again by itself.");
                telemetry.addLine(String.valueOf(e.getMessage()));
                telemetry.addLine("B or Stop = let go");
                telemetry.update();
                sleep(20);
                continue;
            }
            Pose pose = follower.pose();
            double inches = pose.distance(Pose.zero());
            double degrees = Math.toDegrees(Math.atan2(Math.sin(pose.heading()), Math.cos(pose.heading())));
            furthest = Math.max(furthest, inches);
            if (inches > RUNAWAY_INCHES) {
                return String.format(Locale.US, "STOPPED: it was %.0f in away and not coming back. Run step 4, Drive check,"
                        + " in Pedro Tuner. A motor or pod direction may be wrong.", inches);
            }
            String status = String.format(Locale.US, "%s  %.1f in and %.0f deg from the spot",
                    inches <= 1.5 && Math.abs(degrees) <= 5 ? "ON THE SPOT" : "AWAY", inches, degrees);
            if (logTimer.seconds() > 1) {
                logTimer.reset();
                RobotLog.ii("PedroClass", "Hold Test: " + status + " " + SafeFollower.describe(pose));
            }
            telemetry.addLine("HOLDING. Push the frame, then let go. Keep fingers and feet off the wheels.");
            telemetry.addLine(status);
            telemetry.addLine(String.format(Locale.US, "Furthest push: %.1f in", furthest));
            telemetry.addLine("B or Stop = let go");
            telemetry.update();
        }
        return "Stop was pressed.";
    }
}

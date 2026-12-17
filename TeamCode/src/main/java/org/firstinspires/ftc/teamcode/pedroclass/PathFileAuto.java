package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

public abstract class PathFileAuto extends OpMode {
    private final String file;
    private final String asset;
    private final ElapsedTime timer = new ElapsedTime();
    private PathFile project;
    private Follower follower;
    private Command routine;
    private String source = "not checked";
    private String battery;
    private String problem;
    private String result;

    protected PathFileAuto(String file, String asset) {
        this.file = file;
        this.asset = asset;
    }

    protected TunedRobot makeRobot() {
        return TunedRobot.create(hardwareMap, text -> { });
    }

    protected String readAsset(String name) throws IOException {
        try (InputStream in = hardwareMap.appContext.getAssets().open("paths/" + name)) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[4096];
            for (int n; (n = in.read(buffer)) > 0; ) bytes.write(buffer, 0, n);
            return new String(bytes.toByteArray(), StandardCharsets.UTF_8);
        }
    }

    @Override
    public void init() {
        battery = TunedRobot.batteryText(TunedRobot.battery(hardwareMap));
        if (asset.isEmpty()) {
            problem = file + " is not a full Java export. In the Visualizer choose Export Java code, set Include to"
                    + " \"Full code\", and paste all of it into the file.";
            return;
        }
        try {
            project = PathFile.parse(file, readAsset(asset));
        } catch (IOException | RuntimeException e) {
            problem = e.getMessage() == null ? file + " could not be read." : e.getMessage();
            return;
        }
        TunedRobot robot = makeRobot();
        follower = robot.follower;
        source = robot.source;
        if (follower == null) problem = "NO TUNE YET. Run the \"Pedro Tuner\" TeleOp first.";
    }

    @Override
    public void init_loop() {
        if (problem != null) {
            telemetry.addLine("THIS AUTO WILL NOT MOVE");
            telemetry.addLine(problem);
        } else {
            telemetry.addLine("Put the robot at " + SafeFollower.describe(project.start));
            telemetry.addLine("Hold it still, then press Play.");
        }
        showDetails();
    }

    @Override
    public void start() {
        if (problem != null) return;
        List<Command> commands = new ArrayList<>();
        for (PathFile.Item item : project.items) {
            commands.add(item.path != null ? follow(follower, item.path) : waitMs(item.waitMs));
        }
        routine = sequential(commands.toArray(new Command[0]));
        Scheduler.reset();
        follower.setPose(project.start);
        follower.update();
        timer.reset();
        Scheduler.schedule(routine);
    }

    @Override
    public void loop() {
        if (problem != null) {
            telemetry.addLine(problem);
            return;
        }
        if (result == null) {
            follower.update();
            Scheduler.execute();
            if (!Scheduler.isRunning(routine) && !follower.isBusy()) {
                result = String.format(Locale.US, "DONE in %.1f s, %.1f in from the target.",
                        timer.seconds(), follower.pose().distance(project.end));
                follower.stop();
                follower.update();
            }
        }
        telemetry.addLine(result == null ? "Driving..." : result);
        telemetry.addLine(SafeFollower.describe(follower.pose()));
        showDetails();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) follower.drivetrain.stop(true);
    }

    private void showDetails() {
        telemetry.addData("Tune", source);
        telemetry.addData("Battery", battery);
        telemetry.addData("File", file);
        if (project != null) for (String note : project.notes) telemetry.addLine("NOTE: " + note);
    }
}

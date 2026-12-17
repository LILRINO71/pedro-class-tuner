package org.firstinspires.ftc.teamcode.pedroclass.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedroclass.StudentPath;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

// Example: straight ahead, a curve to the left, then back to the start while turning to face forward.
@Autonomous(name = "Path: Example", group = "Class paths")
public class ExamplePath extends StudentPath {

    private final Pose start = at(0, 0, 0);
    private final Pose straightEnd = at(24, 0, 0);
    private final Pose corner = at(48, 0, 0);
    private final Pose curveEnd = at(48, 24, 90);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Path buildPath() {
        return path(
                line(start, straightEnd).constant(start),
                curve(straightEnd, corner, curveEnd).tangent(),
                line(curveEnd, start).linear(curveEnd, start)
        );
    }
}

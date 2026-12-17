package org.firstinspires.ftc.teamcode.pedroclass.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.pedroclass.StudentPath;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

// TEMPLATE. Copy this file (one copy per student), then in your copy:
// 1. Rename the class and the file, like PathSam and PathSam.java.
// 2. Change the name below. It is what you pick on the Driver Station.
// 3. Delete the @Disabled line.
// 4. Change the points.
@Disabled
@Autonomous(name = "Path: MY NAME", group = "Class paths")
public class MyPath extends StudentPath {

    // at(inches forward, inches left, heading in degrees)
    // The robot starts at 0, 0 facing 0. Right is a negative y. Turning left is a positive heading.
    private final Pose start = at(0, 0, 0);
    private final Pose end = at(36, 0, 0);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Path buildPath() {
        // line(a, b)          drives straight from a to b
        // curve(a, pull, b)   drives from a to b and bends toward pull. It does not touch pull.
        //
        // Add one of these after each line or curve:
        // .linear(a, b)       turns smoothly from a's heading to b's heading
        // .constant(a)        keeps a's heading the whole way
        // .tangent()          the front points the way it is driving
        return path(
                line(start, end).linear(start, end)
        );
    }
}

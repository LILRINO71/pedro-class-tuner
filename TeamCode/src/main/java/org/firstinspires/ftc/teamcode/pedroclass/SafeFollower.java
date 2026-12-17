package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;
import java.util.Locale;
import java.util.function.Consumer;

import static com.pedropathing.api.Paths.path;

public class SafeFollower extends Follower {
    private static final double MAX_INCHES_OFF_PATH = 18;
    private static final double MAX_SECONDS_PER_PATH = 20;

    private final ElapsedTime timer = new ElapsedTime();
    private final Consumer<String> screen;
    private boolean started;

    public SafeFollower(Localizer localizer, Drivetrain drivetrain, Algorithm algorithm, Consumer<String> screen) {
        super(localizer, drivetrain, algorithm);
        this.screen = screen;
    }

    @Override
    public void setPose(Pose pose) {
        super.setPose(pose);
        if (!started) screen.accept("Put the robot at " + describe(pose) + ". Hold it still, then press Play.");
    }

    public static String describe(Pose pose) {
        return String.format(Locale.US, "X %.1f, Y %.1f, facing %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    @Override
    public void follow(Path path) {
        started = true;
        timer.reset();
        super.follow(withoutShortcuts(path));
    }

    @Override
    public void update(double deltaTime) {
        try {
            super.update(deltaTime);
        } catch (IllegalStateException e) {
            fail(e.getMessage());
        }
        Pose pose = pose();
        if (Double.isNaN(pose.x() + pose.y() + pose.heading())) fail("The Pinpoint stopped sending a position.");
        if (!following()) return;
        if (closestPose() != null && closestPose().distance(pose) > MAX_INCHES_OFF_PATH) {
            fail("More than 18 in off the path. Check the start spot, the wheels and the tune.");
        }
        if (timer.seconds() > MAX_SECONDS_PER_PATH) fail("One path took longer than 20 seconds.");
    }

    private void fail(String reason) {
        stop();
        drivetrain.stop(true);
        throw new IllegalStateException("STOPPED: " + reason);
    }

    // Pedro looks for the closest point on the whole curve. If one curve ends near where it starts, a small
    // nudge at the start makes Pedro think the robot is already at the end. Those curves get a LoopCurve.
    private static Path withoutShortcuts(Path path) {
        List<PathSegment> segments = path.getSegments();
        Path[] parts = new Path[segments.size()];
        boolean changed = false;
        for (int i = 0; i < parts.length; i++) {
            PathSegment segment = segments.get(i);
            Curve curve = segment.curve;
            boolean loop = curve.startPoint().distance(curve.endPoint()) < 6 && curve.length() > 12;
            changed |= loop;
            parts[i] = path(loop ? new LoopCurve(curve) : curve)
                    .heading(Interpolator.geometric((c, t) -> segment.heading(t)));
        }
        if (!changed) return path;
        return (parts.length == 1 ? parts[0] : path(parts)).with(path.modifiers);
    }

    // The same curve, but the closest point can only move a little at a time.
    private static class LoopCurve implements Curve {
        private static final double WINDOW = 0.15;
        private final Curve curve;

        LoopCurve(Curve curve) {
            this.curve = curve;
        }

        @Override
        public double closestParameter(Vector2D position, double guess) {
            double best = guess;
            for (double reach = WINDOW; reach > 0.0005; reach /= 10) {
                double middle = best;
                for (int i = -10; i <= 10; i++) {
                    double t = Math.min(1, Math.max(0, middle + reach * i / 10));
                    if (curve.get(t).distance(position) < curve.get(best).distance(position)) best = t;
                }
            }
            return best;
        }

        @Override
        public Vector2D get(double t) {
            return curve.get(t);
        }

        @Override
        public double length() {
            return curve.length();
        }

        @Override
        public double remainingDistance(double t) {
            return curve.remainingDistance(t);
        }

        @Override
        public double pathCompletion(double t) {
            return curve.pathCompletion(t);
        }

        @Override
        public double parameter(double pathCompletion) {
            return curve.parameter(pathCompletion);
        }

        @Override
        public Vector2D derivative(double t) {
            return curve.derivative(t);
        }

        @Override
        public Vector2D tangent(double t) {
            return curve.tangent(t);
        }

        @Override
        public double curvature(double t) {
            return curve.curvature(t);
        }
    }
}

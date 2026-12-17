package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.math.Pose;

import java.util.EnumSet;
import java.util.Set;

public enum Step {
    MOTORS("Motors", Start.PLACED, 0, false, 0,
            "Put the robot on a box so all 4 wheels are off the floor.",
            "none, it is on a box.",
            new String[]{"frontLeftName", "frontRightName", "backLeftName", "backRightName",
                    "frontLeftDirection", "frontRightDirection", "backLeftDirection", "backRightDirection"}),
    PODS("Pinpoint pods", Start.PLACED, 0, false, 0,
            "Robot on the floor. You push it by hand. The motors stay off.",
            "2 ft ahead and 2 ft to the left.",
            new String[]{"pinpointName", "xPodDirection", "yPodDirection"}),
    OFFSETS("Pod offsets", Start.ANYWHERE, 0, false, 12,
            "Robot on the floor. It spins in place for 5 seconds.",
            "2 ft on every side.",
            new String[]{"xPodOffset", "yPodOffset"}, MOTORS, PODS),
    DRIVE_CHECK("Drive check", Start.ANYWHERE, 0, false, 120,
            "Robot on the floor. You drive it with the sticks.",
            "4 ft on every side.",
            new String[]{"driveCheck"}, OFFSETS),
    HEADING_BRAKING("Heading braking", Start.ANYWHERE, 0, false, 80,
            "Robot on the floor. It spins left and right 12 times. This takes up to a minute.",
            "2 ft on every side.",
            new String[]{"headingLinear", "headingQuadratic"}, DRIVE_CHECK),
    HEADING_KP("Heading kP", Start.ANYWHERE, 0, false, 10,
            "Robot on the floor. It spins for about 1 second.",
            "2 ft on every side.",
            new String[]{"headingKP"}, DRIVE_CHECK),
    FORWARD_VELOCITY("Max forward speed", Start.FRONT, 8, true, 15,
            "Point the FRONT at the open floor. It drives at FULL power.",
            "the distance below, plus 4 ft to stop.",
            new String[]{"forwardVelocity"}, DRIVE_CHECK),
    FORWARD_DECELERATION("Forward coasting", Start.FRONT, 6, false, 15,
            "Point the FRONT at the open floor. It speeds up, then rolls to a stop.",
            "6 ft ahead.",
            new String[]{"forwardDeceleration"}, FORWARD_VELOCITY),
    FORWARD_BRAKING("Forward braking", Start.FRONT, 7, true, 150,
            "Point the FRONT at the open floor. It drives out and back 5 times, fast.",
            "the distance below plus 4 ft ahead, 3 ft behind, 4 ft on each side.",
            new String[]{"forwardLinear", "forwardQuadratic"}, HEADING_BRAKING, HEADING_KP),
    FORWARD_KP("Forward kP", Start.FRONT, 5, false, 10,
            "Point the FRONT at the open floor. One short drive.",
            "5 ft ahead.",
            new String[]{"forwardPrimary", "forwardSecondary", "coast", "brake"}, DRIVE_CHECK),
    STRAFE_VELOCITY("Max strafe speed", Start.LEFT, 8, true, 15,
            "Point the LEFT side at the open floor. It slides left at FULL power.",
            "the distance below, plus 4 ft to stop.",
            new String[]{"strafeVelocity"}, HEADING_BRAKING, HEADING_KP),
    STRAFE_DECELERATION("Strafe coasting", Start.LEFT, 6, false, 15,
            "Point the LEFT side at the open floor. It speeds up, then slides to a stop.",
            "6 ft to the left.",
            new String[]{"strafeDeceleration"}, STRAFE_VELOCITY),
    STRAFE_BRAKING("Strafe braking", Start.LEFT, 7, true, 150,
            "Point the LEFT side at the open floor. It slides out and back 5 times, fast.",
            "the distance below plus 4 ft to the left, 3 ft right, 4 ft front and back.",
            new String[]{"strafeLinear", "strafeQuadratic"}, HEADING_BRAKING, HEADING_KP),
    STRAFE_KP("Strafe kP", Start.LEFT, 5, false, 10,
            "Point the LEFT side at the open floor. One short slide.",
            "5 ft to the left.",
            new String[]{"strafePrimary", "strafeSecondary"}, HEADING_BRAKING, HEADING_KP),
    LINE_TEST("Test: line and back", Start.FRONT, 8, false, 30,
            "Point the FRONT at the open floor. It drives 4 ft out and back with your new tune.",
            "8 ft ahead, 3 ft on the other sides.",
            new String[]{"lineTest"}, FORWARD_DECELERATION, STRAFE_DECELERATION, FORWARD_BRAKING,
            STRAFE_BRAKING, FORWARD_KP, STRAFE_KP);

    // Where the robot has to be when the step begins.
    private enum Start { PLACED, ANYWHERE, FRONT, LEFT }

    public final String title;
    private final Start start;
    private final int feetAhead;
    public final boolean hasDistance;
    public final double timeoutSeconds;
    public final String where;
    public final String floor;
    public final String[] keys;
    private final Step[] needs;

    Step(String title, Start start, int feetAhead, boolean hasDistance, double timeoutSeconds, String where,
         String floor, String[] keys, Step... needs) {
        this.title = title;
        this.start = start;
        this.feetAhead = feetAhead;
        this.hasDistance = hasDistance;
        this.timeoutSeconds = timeoutSeconds;
        this.where = where;
        this.floor = floor;
        this.keys = keys;
        this.needs = needs;
    }

    public int defaultDistance() {
        return this == FORWARD_BRAKING || this == STRAFE_BRAKING ? 36 : 48;
    }

    public boolean movesByItself() {
        return timeoutSeconds > 0 && this != DRIVE_CHECK;
    }

    // True if nobody has to touch the robot or clear more floor between the two steps.
    // robot = where the robot is now, measured from where the previous step began.
    public boolean canFollow(Step previous, int previousDistance, Pose robot) {
        if (start == Start.ANYWHERE) return true;
        if (start == Start.PLACED || start != previous.start || robot == null) return false;
        double ahead = start == Start.FRONT ? robot.x() : robot.y();
        double sideways = start == Start.FRONT ? robot.y() : robot.x();
        double cleared = previous.feetAhead * 12 + (previous.hasDistance ? previousDistance - previous.defaultDistance() : 0);
        double turned = Math.abs(Math.atan2(Math.sin(robot.heading()), Math.cos(robot.heading())));
        return ahead > -6 && ahead + feetAhead * 12 <= cleared && Math.abs(sideways) < 6 && turned < Math.toRadians(10);
    }

    public Step missing(Tune tune) {
        for (Step need : needs) {
            Step earlier = need.missing(tune);
            if (earlier != null) return earlier;
            if (!tune.done(need)) return need;
        }
        return null;
    }

    public Set<Step> dependents() {
        Set<Step> found = EnumSet.noneOf(Step.class);
        for (Step step : values()) {
            for (Step need : step.needs) {
                if (need == this || found.contains(need)) found.add(step);
            }
        }
        return found;
    }
}

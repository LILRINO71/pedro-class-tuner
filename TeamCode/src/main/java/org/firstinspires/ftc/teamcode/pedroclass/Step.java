package org.firstinspires.ftc.teamcode.pedroclass;

import java.util.EnumSet;
import java.util.Set;

/**
 * Every tuning step, in order. The Foresight steps follow ForesightTuner.run() in the official
 * Quickstart. The last constructor arguments are the steps whose numbers this step uses.
 */
public enum Step {
    MOTORS("Motor directions", false, 0,
            "Put the robot on a box so all 4 wheels are off the floor.",
            "none, it is on a box.",
            new String[]{"frontLeftDirection", "frontRightDirection", "backLeftDirection", "backRightDirection"}),
    PODS("Pod directions", false, 0,
            "Robot on the floor. You push it by hand. The motors stay off.",
            "2 ft ahead and 2 ft to the left.",
            new String[]{"xPodDirection", "yPodDirection"}),
    OFFSETS("Pod offsets", false, 12,
            "Robot on the floor. It spins in place for 5 seconds.",
            "2 ft on every side.",
            new String[]{"xPodOffset", "yPodOffset"}, MOTORS, PODS),
    DRIVE_CHECK("Drive check", false, 120,
            "Robot on the floor. You drive it with the sticks.",
            "4 ft on every side.",
            new String[]{"driveCheck"}, OFFSETS),
    HEADING_BRAKING("Heading braking", false, 80,
            "Robot on the floor. It spins left and right 12 times. This takes up to a minute.",
            "2 ft on every side.",
            new String[]{"headingLinear", "headingQuadratic"}, DRIVE_CHECK),
    HEADING_KP("Heading kP", false, 10,
            "Robot on the floor. It spins for about 1 second.",
            "2 ft on every side.",
            new String[]{"headingKP"}, DRIVE_CHECK),
    FORWARD_VELOCITY("Max forward speed", true, 15,
            "Point the FRONT at the open floor. It drives at FULL power.",
            "the distance below, plus 4 ft to stop.",
            new String[]{"forwardVelocity"}, DRIVE_CHECK),
    STRAFE_VELOCITY("Max strafe speed", true, 15,
            "Point the LEFT side at the open floor. It slides left at FULL power.",
            "the distance below, plus 4 ft to stop.",
            new String[]{"strafeVelocity"}, HEADING_BRAKING, HEADING_KP),
    FORWARD_DECELERATION("Forward coasting", false, 15,
            "Point the FRONT at the open floor. It speeds up, then rolls to a stop.",
            "6 ft ahead.",
            new String[]{"forwardDeceleration"}, FORWARD_VELOCITY),
    STRAFE_DECELERATION("Strafe coasting", false, 15,
            "Point the LEFT side at the open floor. It speeds up, then slides to a stop.",
            "6 ft to the left.",
            new String[]{"strafeDeceleration"}, STRAFE_VELOCITY),
    FORWARD_BRAKING("Forward braking", true, 150,
            "Point the FRONT at the open floor. It drives out and back 5 times, fast.",
            "the distance below plus 4 ft ahead, 3 ft behind, 4 ft on each side.",
            new String[]{"forwardLinear", "forwardQuadratic"}, HEADING_BRAKING, HEADING_KP),
    STRAFE_BRAKING("Strafe braking", true, 150,
            "Point the LEFT side at the open floor. It slides out and back 5 times, fast.",
            "the distance below plus 4 ft to the left, 3 ft right, 4 ft front and back.",
            new String[]{"strafeLinear", "strafeQuadratic"}, HEADING_BRAKING, HEADING_KP),
    FORWARD_KP("Forward kP", false, 10,
            "Point the FRONT at the open floor. One short drive.",
            "5 ft ahead.",
            new String[]{"forwardPrimary", "forwardSecondary", "coast", "brake"}, DRIVE_CHECK),
    STRAFE_KP("Strafe kP", false, 10,
            "Point the LEFT side at the open floor. One short slide.",
            "5 ft to the left.",
            new String[]{"strafePrimary", "strafeSecondary"}, HEADING_BRAKING, HEADING_KP),
    LINE_TEST("Test: line and back", false, 30,
            "Point the FRONT at the open floor. It drives 4 ft out and back with your new tune.",
            "8 ft ahead, 3 ft on the other sides.",
            new String[]{"lineTest"}, FORWARD_DECELERATION, STRAFE_DECELERATION, FORWARD_BRAKING,
            STRAFE_BRAKING, FORWARD_KP, STRAFE_KP);

    public final String title;
    public final boolean hasDistance;
    /** A moving step is stopped after this many seconds. */
    public final double timeoutSeconds;
    public final String where;
    public final String floor;
    public final String[] keys;
    private final Step[] needs;

    Step(String title, boolean hasDistance, double timeoutSeconds, String where, String floor,
         String[] keys, Step... needs) {
        this.title = title;
        this.hasDistance = hasDistance;
        this.timeoutSeconds = timeoutSeconds;
        this.where = where;
        this.floor = floor;
        this.keys = keys;
        this.needs = needs;
    }

    /** The official defaults: 48 in for the speed steps, 36 in for the braking steps. */
    public int defaultDistance() {
        return this == FORWARD_BRAKING || this == STRAFE_BRAKING ? 36 : 48;
    }

    /** The first unfinished step this one needs, or null if it can run. */
    public Step missing(Tune tune) {
        for (Step need : needs) {
            Step earlier = need.missing(tune);
            if (earlier != null) return earlier;
            if (!tune.done(need)) return need;
        }
        return null;
    }

    /** Every later step that used this step's numbers. */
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

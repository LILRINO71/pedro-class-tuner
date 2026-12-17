package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Map;
import java.util.function.Supplier;

/**
 * Sits between a tuning step and the motors. Every step sends a drive command on every loop, so this
 * is where the stop button, the time limit and bad numbers are caught.
 */
public class SafeDrive implements Drivetrain {
    private final Drivetrain real;
    private final Supplier<String> stopReason;

    /** stopReason returns null while it is safe to keep going. */
    public SafeDrive(Drivetrain real, Supplier<String> stopReason) {
        this.real = real;
        this.stopReason = stopReason;
    }

    /** Throwing ends the step, so nothing from it gets saved. */
    private void check(String problem) {
        if (problem == null) return;
        real.stop(true);
        throw new IllegalStateException(problem);
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        check(stopReason.get());
        // Pedro's motor class ignores NaN and keeps the old power, so the robot would not stop.
        double sum = powers.forward() + powers.strafe() + powers.turn();
        check(Double.isNaN(sum) || Double.isInfinite(sum) ? "The drive power was not a number." : null);
        real.drive(powers, manual);
    }

    @Override
    public void stop() {
        real.stop();
        check(stopReason.get());
    }

    @Override
    public void stop(boolean brake) {
        real.stop(brake);
        check(stopReason.get());
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        return real.maxScaling(current, delta);
    }

    @Override
    public Map<String, Object> debug() {
        return real.debug();
    }

    @Override
    public double interpolateAcceleration(double xRadius, double yRadius, double theta) {
        return real.interpolateAcceleration(xRadius, yRadius, theta);
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        return real.interpolateVelocity(xRadius, yRadius, theta);
    }
}

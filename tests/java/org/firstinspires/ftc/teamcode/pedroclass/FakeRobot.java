package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

/** A pretend mecanum robot with pretend pods. It runs in real time because the official steps do. */
class FakeRobot {
    static final double FORWARD_SPEED = 60, STRAFE_SPEED = 45, TURN_SPEED = 8;
    static final double MOTOR_TAU = 0.2, COAST_TAU = 0.5;
    static final double X_POD_OFFSET = 3.0, Y_POD_OFFSET = -5.0;
    /** The setting that makes each wheel drive forward: FL, FR, BL, BR. */
    static final Direction[] WHEEL_DIRECTIONS = {Direction.REVERSE, Direction.FORWARD, Direction.REVERSE, Direction.FORWARD};
    static final boolean X_POD_REVERSED = true, Y_POD_REVERSED = false;

    private final Map<String, Object> devices = new HashMap<>();
    /** The SDK's own lookup needs its Android library, so this one just looks in the map. */
    final HardwareMap hardwareMap = new HardwareMap(null, null) {
        @Override public <T> T tryGet(Class<? extends T> type, String name) {
            Object device = devices.get(name);
            return type.isInstance(device) ? type.cast(device) : null;
        }

        @Override public java.util.SortedSet<String> getAllNames(Class<? extends com.qualcomm.robotcore.hardware.HardwareDevice> type) {
            java.util.SortedSet<String> names = new java.util.TreeSet<>();
            for (Map.Entry<String, Object> device : devices.entrySet()) if (type.isInstance(device.getValue())) names.add(device.getKey());
            return names;
        }
    };
    final double[] power = new double[4];
    final Direction[] direction = {Direction.FORWARD, Direction.FORWARD, Direction.FORWARD, Direction.FORWARD};
    final boolean[] brake = new boolean[4];
    volatile double volts = 13.0;
    /** Simulates a wheel that slips or a bad cable: multiplies the forward pod reading. */
    volatile double forwardPodScale = 1;
    /** Simulates a loose I2C cable: while this is true every read gives zeros, like the FTC SDK does. */
    volatile boolean podsUnplugged;
    private volatile boolean lastReadFailed;
    double vx, vy, omega, heading;
    private long last = System.nanoTime();
    private FakePods pods;

    static final String[] NAMES = {"leftFront", "rightFront", "leftBack", "rightBack"};
    volatile double armPower;

    FakeRobot() {
        String[] names = NAMES;
        devices.put("arm", Proxy.newProxyInstance(getClass().getClassLoader(), new Class[]{DcMotorEx.class}, (proxy, method, args) -> {
            if (method.getName().equals("setPower")) armPower = (Double) args[0];
            if (method.getName().equals("hashCode")) return 50;
            if (method.getName().equals("equals")) return proxy == args[0];
            return method.getReturnType() == String.class ? "fake" : null;
        }));
        for (int i = 0; i < 4; i++) {
            int wheel = i;
            devices.put(names[i], Proxy.newProxyInstance(getClass().getClassLoader(),
                    new Class[]{DcMotorEx.class}, (proxy, method, args) -> {
                        synchronized (this) {
                            advance();
                            switch (method.getName()) {
                                case "setPower": power[wheel] = (Double) args[0]; return null;
                                case "getPower": return power[wheel];
                                case "setDirection": direction[wheel] = (Direction) args[0]; return null;
                                case "setZeroPowerBehavior": brake[wheel] = args[0] == DcMotor.ZeroPowerBehavior.BRAKE; return null;
                                case "hashCode": return wheel;
                                case "equals": return proxy == args[0];
                                default: return method.getReturnType() == String.class ? "fake" : null;
                            }
                        }
                    }));
        }
        hardwareMap.put("battery", (VoltageSensor) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class[]{VoltageSensor.class}, (proxy, method, args) -> {
                    if (method.getName().equals("getVoltage")) return volts;
                    if (method.getName().equals("hashCode")) return 99;
                    if (method.getName().equals("equals")) return proxy == args[0];
                    return method.getReturnType() == String.class ? "fake" : null;
                }));
    }

    synchronized boolean motorsOff() {
        return armPower == 0 && power[0] == 0 && power[1] == 0 && power[2] == 0 && power[3] == 0;
    }

    /** Pushes the robot by hand. */
    synchronized void push(double forward, double left, double turn) {
        advance();
        if (pods != null) pods.move(forward, left, turn);
        heading += turn;
    }

    private synchronized void advance() {
        long now = System.nanoTime();
        double time = Math.min((now - last) / 1e9, 3);
        last = now;
        double[] w = new double[4];
        boolean coasting = true;
        for (int i = 0; i < 4; i++) {
            w[i] = power[i] * (direction[i] == WHEEL_DIRECTIONS[i] ? 1 : -1);
            if (power[i] != 0 || brake[i]) coasting = false;
        }
        double tau = coasting ? COAST_TAU : MOTOR_TAU;
        double forward = (w[0] + w[1] + w[2] + w[3]) / 4 * FORWARD_SPEED;
        double strafe = (-w[0] + w[1] + w[2] - w[3]) / 4 * STRAFE_SPEED;
        double turn = (-w[0] + w[1] - w[2] + w[3]) / 4 * TURN_SPEED;
        while (time > 0) {
            double dt = Math.min(time, 0.001);
            time -= dt;
            double blend = 1 - Math.exp(-dt / tau);
            vx += (forward - vx) * blend;
            vy += (strafe - vy) * blend;
            omega += (turn - omega) * blend;
            heading += omega * dt;
            if (pods != null) pods.move(vx * dt, vy * dt, omega * dt);
        }
    }

    Localizer pods(boolean xReversed, boolean yReversed, double xOffset, double yOffset) {
        pods = new FakePods(xReversed, yReversed, xOffset, yOffset);
        return new SafeLocalizer(pods, () -> lastReadFailed ? "NOT_READY" : null);
    }

    /** What a Pinpoint would report with these settings. */
    class FakePods implements Localizer {
        private final double xSign, ySign, xError, yError;
        private double x, y, h;
        private MotionState state = MotionState.zero();

        FakePods(boolean xReversed, boolean yReversed, double xOffset, double yOffset) {
            xSign = xReversed == X_POD_REVERSED ? 1 : -1;
            ySign = yReversed == Y_POD_REVERSED ? 1 : -1;
            xError = xSign * X_POD_OFFSET - xOffset;
            yError = ySign * Y_POD_OFFSET - yOffset;
        }

        /** The forward pod sits X_POD_OFFSET to the left, the strafe pod sits Y_POD_OFFSET ahead. */
        void move(double forward, double left, double turn) {
            double f = xSign * forward * forwardPodScale - turn * xError;
            double l = ySign * left + turn * yError;
            double middle = h + turn / 2;
            x += f * Math.cos(middle) - l * Math.sin(middle);
            y += f * Math.sin(middle) + l * Math.cos(middle);
            h += turn;
        }

        @Override
        public void setPose(Pose pose) {
            synchronized (FakeRobot.this) {
                advance();
                x = pose.x();
                y = pose.y();
                h = pose.heading();
                state = state.withPose(pose);
            }
        }

        @Override
        public MotionState state() {
            return state;
        }

        @Override
        public void update() {
            try {
                Thread.sleep(3);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            synchronized (FakeRobot.this) {
                advance();
                lastReadFailed = podsUnplugged;
                if (lastReadFailed) {
                    state = MotionState.zero();
                    return;
                }
                double f = xSign * vx * forwardPodScale - omega * xError;
                double l = ySign * vy + omega * yError;
                state = MotionState.ofVelocity(new Pose(x, y, h), new Velocity(
                        f * Math.cos(h) - l * Math.sin(h), f * Math.sin(h) + l * Math.cos(h), omega));
            }
        }

        @Override
        public void reset() {
        }
    }
}

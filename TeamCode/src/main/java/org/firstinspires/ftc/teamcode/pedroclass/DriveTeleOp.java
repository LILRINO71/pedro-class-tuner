package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Drive", group = "Pedro class")
public class DriveTeleOp extends OpMode {
    private Mecanum drivetrain;

    @Override
    public void init() {
        Tune.Loaded saved = Tune.load(TunedRobot.folder(), TunedRobot.robotName());
        if (saved.status != Tune.Status.OK || !saved.tune.done(Step.MOTORS)) {
            throw new IllegalStateException("Run \"Pedro Tuner\" first. It finds the motors. " + saved.message);
        }
        drivetrain = new Mecanum(hardwareMap, saved.tune.mecanumConfig());
        telemetry.addLine("Left stick drives, right stick turns. Hold the right trigger to go slow.");
    }

    @Override
    public void loop() {
        double speed = gamepad1.right_trigger > 0.2 ? 0.3 : 0.8;
        drivetrain.drive(new DrivePowers(-gamepad1.left_stick_y * speed, -gamepad1.left_stick_x * speed,
                -gamepad1.right_stick_x * speed), true);
    }

    @Override
    public void stop() {
        if (drivetrain != null) drivetrain.stop(true);
    }
}

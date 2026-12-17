package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroclass.TunedRobot;

// Nothing here needs changing. Code from the Pedro Visualizer calls this to get the saved tune.
public class Constants {
    public static Follower create(HardwareMap hardwareMap) {
        return TunedRobot.forPastedCode(hardwareMap);
    }
}

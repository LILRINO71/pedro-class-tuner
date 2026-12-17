package org.firstinspires.ftc.teamcode.pedroclass;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;

// The only settings that live in code. The tuner finds everything else and saves it on the robot.
public class RobotSetup {
    // goBILDA_4_BAR_POD or goBILDA_SWINGARM_POD
    public static GoBildaOdometryPods POD_TYPE = GoBildaOdometryPods.goBILDA_4_BAR_POD;

    // true = use the tune saved on the robot. false = use the one in teamcode/pedro/Constants.java.
    public static boolean USE_SAVED_TUNE = true;
}

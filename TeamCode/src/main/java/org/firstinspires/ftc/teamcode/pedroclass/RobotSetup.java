package org.firstinspires.ftc.teamcode.pedroclass;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;

// FILL THIS IN ONCE PER ROBOT. Everyone on the team uses the same copy.
public class RobotSetup {
    // A name for this robot, like "Robot 2". A saved tune only works on the robot it was made on.
    public static String ROBOT_NAME = "CHANGE ME";

    // The names from your robot configuration on the Driver Station. Spelling and capitals must match.
    // This kit is for mecanum wheels only.
    public static String FRONT_LEFT = "frontLeft";
    public static String FRONT_RIGHT = "frontRight";
    public static String BACK_LEFT = "backLeft";
    public static String BACK_RIGHT = "backRight";
    public static String PINPOINT = "pinpoint";

    // goBILDA_4_BAR_POD or goBILDA_SWINGARM_POD
    public static GoBildaOdometryPods POD_TYPE = GoBildaOdometryPods.goBILDA_4_BAR_POD;

    // true = use the tune saved on the robot. false = always use Constants.java.
    public static boolean USE_SAVED_TUNE = true;

    // Motor directions, pod directions and pod offsets are not here on purpose.
    // The tuner measures them and saves them with the tune.
}

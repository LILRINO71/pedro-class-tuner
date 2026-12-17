# Pedro class project

A complete Android Studio project for the class robots. It finds the motors, tunes Pedro Pathing 3 from the Driver Station, saves the tune on the robot, and turns every student's Visualizer path into its own Autonomous. Nobody writes code.

Needs mecanum wheels, a goBILDA Pinpoint with 4-bar pods, and a robot configuration on the Control Hub. **Most tuning steps have run on a real robot. Forward braking, the line test and paths have not finished on one yet. Keep a hand on Stop.**

**Who does what**

| Who | When | What |
|---|---|---|
| Uploader (one person per team) | Once, then when paths change | Puts the project on the robot |
| Whole team | Once per robot | Runs the tuner |
| Each student | Any time | Draws a path and sends the code to the uploader |

## 1. Uploader: put the project on the robot

1. Unzip `pedro-class-project.zip`. In Android Studio choose **File > Open** and pick the `pedro-class-project` folder. Wait until the bar at the bottom stops. The first time needs internet.
2. Connect the laptop to the Control Hub with a USB cable and turn the robot on.
3. Press the green **Run** arrow (TeamCode). Wait for the robot to restart.

All the students' paths on your team live together in this one project, on the uploader's laptop.

## 2. Team: tune the robot

Use a full battery, gamepad 1 and a clear floor about 12 ft long and 8 ft wide. Keep one person on Stop.

1. On the Driver Station, pick the TeleOp **Pedro Tuner**, press Init, then Play.
2. **Motors.** Put the robot on a box. It shows each motor in the robot's configuration. If the name is an arm, a lift or anything else that is not a wheel, press X and do not spin it. For a wheel, hold A to spin it, pick which wheel turned, then say which way the top of the wheel moved.
3. **Pods.** Put the robot on the floor. Push it forward 12 inches, then left 12 inches. Let go and stand clear.
4. From here it runs by itself. It counts down before every move. It stops and waits for **A** only when you have to drive it, turn it, move it back or clear more floor. The screen says which.
5. **B** or **Stop** stops the robot at any time. Finished steps are saved. Press Play again later and it carries on from there.

At the end it drives a line and back to check the tune. After that, the TeleOp **Drive** drives the robot with the sticks.

### Test holding still

After step 14, pick the TeleOp **Hold Test**. Clear 4 ft on every side. Press Init, hold the robot still, then press Play. It holds that spot until you press B or Stop. Push the frame and let go, and it should come back. Keep fingers and feet off the wheels. If the Pinpoint drops out, the motors stop and it holds again by itself when the Pinpoint is back. It only quits by itself if it gets 4 ft away.

### Test the paths

After the tune is complete, pick the TeleOp **Path Test**. Mark the robot's spot with tape and clear 5 ft ahead, 5 ft to the left and 3 ft on the other sides. Press Init, hold the robot still, press Play, then A. It drives forward, slides left, curves back while turning, and ends where it started. The screen says GOOD or BAD for each path. Also look at the tape: if the screen says GOOD but the robot is not on its spot, the pods or their offsets are wrong. B or Stop stops it.

## 3. Student: make your path

1. Open [visualizer.pedropathing.com](https://visualizer.pedropathing.com) and draw your path.
2. Choose **Export Java code**. Set **Include** to **Full code**. Copy all of it.
3. Paste it into a new Notepad file. Save it with your own name, like `Sam.txt`. The file name is what you will see on the Driver Station. Send it to the uploader.
4. The uploader puts it in the project's `TeamCode/students` folder and presses **Run** again. Don't change anything in the code. The project gives each path its own name.
5. On the Driver Station, pick your name under Autonomous. Press Init.
6. Put the robot at the start position on the screen, facing the right way. Hold it still, clear the floor, then press Play.

**One bad paste stops the whole team's build.** The error names the file, like `Student_Sam.java`. Take that file out of `students`, press Run again, and paste it again later.

**The other way: send the project file.** Choose **Export project as PP JSON** and send the `.pp.json` file instead. Name it after yourself. It goes in the same folder. A bad file does not stop the build: only that Autonomous refuses to move, and it says why. Use one way or the other, not both.

The two ways treat waits differently. The Java export leaves waits out. The project file keeps them, including "Wait after the path".

## Where the tune is

The tune is saved on the robot, in `FIRST/pedro-tune/tune.txt`. That is the same folder where the robot keeps its configuration. Any laptop that sends this project to that robot uses it, and sending the project again does not touch it.

These things lose it:

- **Y** (start over) in Pedro Tuner. The old file is kept as `old-tune.txt`.
- Deleting the `FIRST/pedro-tune` folder, or wiping or resetting the Control Hub.
- Swapping the Control Hub. The tune stays on the old one.

Renaming the Control Hub does not lose it, but paths stop using it. Open Pedro Tuner and press A to keep it.

For a backup, open **View > Tool Windows > Device Explorer** in Android Studio with the robot on USB and save `/sdcard/FIRST/pedro-tune/tune.txt`. Don't edit it. Each robot needs its own tune.

## Why not the official tuning page?

The official page sends its numbers only after the last step. If the connection drops before that, the robot cancels the whole run and every number is lost. This project runs the same official tuning steps, but on the Driver Station, and saves after each one.

## Fix common problems

| Problem | Fix |
|---|---|
| The build fails and names `Student_...` | That file is a bad paste. Take it out of `TeamCode/students`. |
| Your Auto says it is not a full Java export | Set Include to "Full code" and export again. |
| Your Auto is called "Sam (2)" | Two files have the same name. Rename or delete one. |
| "NO TUNE YET" | Finish Pedro Tuner on this robot. |
| A motor is missing from the list | Add it to the robot configuration on the Driver Station. |
| "The robot configuration has no goBILDA Pinpoint" | Add it to the configuration on its I2C port. |
| "more than 24 in past the test's ends" | The robot needs too much room to stop. Move it back to the start and use D-pad left for a shorter distance. Or do the kP step first, then press X on the braking step to use an estimate. The line test checks it. |
| "The Pinpoint stopped answering" | Its cable dropped out. Push in both ends of the I2C cable and both pod cables. Keep them away from the motor wires and tape them down. Swap the cable if it happens again. |
| "robot isn't moving, check motors and localizer" | A pod is off the floor or unplugged, or the battery is low. |
| "More than 18 in off the path" | The robot slipped, hit something, or the tune is bad. Check the start position and the battery. |
| The motors or the configuration changed | In Pedro Tuner, press B, pick step 1 and do it again. |
| It misses the end of the path | Charge the battery and redo the braking and kP steps. |

Swingarm pods: change `POD_TYPE` in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroclass/RobotSetup.java`. It is the only setting in code.

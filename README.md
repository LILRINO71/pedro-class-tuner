# Pedro class tuner

Tune Pedro Pathing 3 from the Driver Station with a gamepad. The laptop only sends the code. Each student then drives their own path on the team's tune.

Needs mecanum wheels, a goBILDA Pinpoint and the [official Pedro 3 Quickstart](https://github.com/Pedro-Pathing/Quickstart). **Not tried on a real robot yet. Keep a hand on Stop.**

## Install (once per laptop)

1. Copy the `TeamCode` folder from the zip onto the Quickstart's `TeamCode` folder. Choose merge. It only adds files. If your Quickstart was downloaded before December 16, 2026, also follow `if-it-does-not-build/README.md`.
2. Open `TeamCode/.../teamcode/pedroclass/RobotSetup.java`. Set the robot name, the motor names and the Pinpoint name. They must match the robot configuration. Everyone on the team uses the same copy.
3. Send the code to the robot over USB.

## Tune (once per robot)

1. On the Driver Station, run the TeleOp **Pedro Tuner** and use gamepad 1.
2. Do the 15 steps in order. Each screen says where to put the robot and how much floor to clear. **A** starts a step. **B** or **Stop** stops it.
3. Every finished step is saved on the robot, so you can stop and carry on later. Open a finished step to redo it. **Y** starts over.
4. Use a full battery. Step 15 drives a line and back to check the tune.

## Share the tune

Same robot: do nothing. The tune is on the robot, and every path uses it.

Another laptop, or a robot that was wiped: in Android Studio open **View > Tool Windows > Device Explorer** with the robot on USB. Save `/sdcard/FIRST/pedro-tune/tune.txt` and send it to your team. To put it back, upload it to the same folder. Don't edit it, or the robot will call it damaged.

A tune only works on the robot it was made on. If the name in the file and the name in `RobotSetup.java` differ, the robot says so and ignores the file.

To keep the tune in your code too, save `Constants.java` from the same folder over the one in `teamcode/pedro`. It is there after step 14. The saved file still wins unless you set `USE_SAVED_TUNE = false`.

## Add your own path

1. In `pedroclass/paths`, copy `MyPath.java` and name the copy after yourself, like `PathSam`.
2. Change the name in `@Autonomous`, delete `@Disabled`, and change the points. `ExamplePath.java` shows a line, a curve and a turn.
3. Send the code. Pick your path under Autonomous. The screen shows which tune is used and how much floor to clear before you press Play.

## Fix common problems

| Problem | Fix |
|---|---|
| The code does not build and mentions `AutoOffsets` or `ForesightTuner` | Your Quickstart is too old. See `if-it-does-not-build`. |
| "First set ROBOT_NAME" | Fill in `RobotSetup.java` and send the code again. |
| A motor or the Pinpoint is not found | The name in `RobotSetup.java` does not match the robot configuration. |
| The wrong wheel spins in step 1 | Two motor names or cables are swapped. |
| "robot isn't moving, check motors and localizer" | A pod is not touching the floor or is unplugged, or the battery is low. |
| A path says "NO TUNE YET" | Finish steps 1 to 14, or check the robot name. |
| The robot misses the end of its path | Charge the battery, put it exactly on its start spot, then redo steps 11 to 14. |
| The tune is damaged | The robot uses its backup, one step older. If both are bad, start a new tune or upload a good `tune.txt`. |

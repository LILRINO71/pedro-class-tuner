# Notes for whoever looks after this kit

## Status

It has not run on a real robot. It builds in the official Quickstart, and the tests run the real OpModes against a pretend robot. A pretend robot has no wheel slip, no uneven floor and no loose cables.

Built against Quickstart commit `d06a187` (December 16, 2026): FTC SDK 12.0.0, `com.pedropathing:revhub:3.0.2`, `com.pedropathing:tuning:1.0.3`.

The tuning steps are the official classes from the Quickstart (`ForesightTuner.java`, `AutoOffsets.java`). `OfficialSteps.java` runs them one at a time without the web page. The motor and pod direction tests are short copies of the official ones. The floor sizes, time limits and the low battery warning (12.0 V) are my own choices, not Pedro's.

Run `tools/check.sh` to build the kit in a clean Quickstart, run the tests and make the zip.

## First run on the real robot

1. Check the Pedro version in the school project's `build.dependencies.gradle`. If it is older than the versions above, use `if-it-does-not-build`.
2. Fill in `RobotSetup.java` and send the code over USB.
3. Put the robot on a box. Do step 1. Let go of A and check that the wheel stops.
4. Start step 1 again and press Stop while holding A. The wheel must stop.
5. Put it on the floor. Do steps 2 to 4. In step 4, check that X, Y and heading go up as the screen says. Then spin in place. X and Y should stay close to where they were. If they swing in a circle, redo step 3.
6. Step 5 is the first one that moves by itself. Press B partway through. It must stop and save nothing. Then run it fully.
7. Turn the robot off and on. Open Pedro Tuner. Steps 1 to 5 must still say DONE.
8. Do the rest with one person on Stop. Steps 7, 8, 11 and 12 are the fast ones.
9. Run "Path: Example", then your own path.
10. Save `tune.txt` to a laptop.

## If you would rather use the official page

These need no new code. Both come from reading the source. **Neither has been tried.**

Why the official page loses work: it uses two connections to the robot, port 10158 for the page and port 12649 for the live data. When the live connection drops, the robot cancels the whole run. The numbers only appear at the end, so a Wi-Fi drop loses all of them.

**Browser on the Driver Hub.** The Driver Hub is already on the robot's Wi-Fi. Start the official tuner, open a browser on the Driver Hub and go to `http://192.168.43.1:10158`. It is a plain web page, so it should open. Unknown: whether the Driver Hub has a browser that can show it, and whether leaving the Driver Station app stops the OpMode. A phone that is already allowed on the robot's Wi-Fi should work the same way.

**USB cable from the laptop.** Both ports have to be forwarded:

    adb forward tcp:10158 tcp:10158
    adb forward tcp:12649 tcp:12649

Then open `http://localhost:10158`. The page looks for the live data on the same address it was opened from, so the source supports this. `adb` comes with Android Studio. Run the two lines again if the cable is unplugged. The robot has to drive with the cable on, so have someone walk with the laptop and keep the cable clear of the wheels.

Only one page can be connected at a time.

## Still unknown

- The motor names, the drivetrain and the Pedro version on the school robot.
- What the teacher allows for shared code and AI help. Ask before handing this out.

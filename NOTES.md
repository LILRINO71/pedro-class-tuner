# Notes for whoever looks after this project

## Status

First real run: December 17, 2026, on FTC-W3da. Pedro Tuner saved every step except Forward braking (9) and the line test (15).

- Step 9 stopped with "more than 24 in past the test's ends". At the official full power this robot needs about 25 in to stop. The step now uses 65% power. After the kP step, X skips a braking step and saves an estimate (`OfficialSteps.estimateBraking`). For this robot's strafe braking, which was measured, the estimate is within 1 in at full speed.
- The log also shows the Pinpoint's I2C connection failing twice (`I2C_TIMEOUT_SDA_STUCK`). The SDK returns zeros for a failed read, which looks like a robot that jumped to 0, 0 and stopped. `SafeLocalizer` keeps the last good position for up to 0.3 s and then stops the robot.
- Every failed step writes its reason to the robot's log: `adb logcat -d | grep PedroClass`.

The app builds, and the tests run the real OpModes against a pretend robot. A pretend robot has no wheel slip and no uneven floor. These were not seen on real hardware either:

- The student Autos showing up in the Driver Station list. The tests only check that each file becomes its own class with its own name.
- The tune surviving a new upload. The SDK source says the `FIRST` folder is "non-volatile storage" and keeps the robot configurations there.

## What it is made of

- The official Pedro 3 Quickstart, commit `d06a187` (December 16, 2026): FTC SDK 12.0.0, `com.pedropathing:revhub:3.0.2`, `com.pedropathing:tuning:1.0.3`. Added: `com.pedropathing.ivy:pedro:1.1.1`, which the Visualizer's Java export needs.
- The tuning steps are the official classes in `pedro/procedures`. `OfficialSteps.java` runs them one at a time without the web page. The motor and pod direction tests are short versions of the official ones. The floor sizes, time limits, countdowns and the low battery warning (12.0 V) are choices made here, not Pedro's.
- `TeamCode/students.gradle` makes one Autonomous for each file in `TeamCode/students`. Every Visualizer export is called `AutoPath`, so two would clash. This renames them during the build. The students' files are not changed.
- `teamcode/Constants.java` is what the Visualizer's export calls to get its follower. It returns the saved tune in a `SafeFollower`, which stops the robot if it is 18 in off the path or one path takes over 20 seconds.
- `SafeFollower` also handles loops drawn as one curve. With Pedro alone, a loop that ended 1 in from its start finished at once when the pretend robot was bumped 1.5 in before Play.
- `PathFile.java` reads the Visualizer's project files. Its rules and the `tests/students/fixture-*` files come from Pedro-Pathing/Visualizer, commit `4115cae`, Apache License 2.0 (<http://www.apache.org/licenses/LICENSE-2.0>).

`tools/check.sh <new folder>` copies the project, builds it, runs the tests, makes the zip and builds the zip.

## First run on the real robot

1. Send the project over USB. Run Pedro Tuner with the robot on a box. In step 1, let go of A and check that the motor stops. Then press Stop while holding A. It must stop.
2. Put it on the floor for step 2. Let the countdown for step 3 start and press B. Nothing must move.
3. In step 4, check that X, Y and heading go up as the screen says. Then spin in place. X and Y should stay close to where they were. If they swing in a circle, redo step 3.
4. Press B while step 5 is moving. It must stop and save nothing.
5. Turn the robot off and on, and send the project again. Pedro Tuner must carry on at step 5.
6. Do the rest with one person on Stop. Steps 7, 9, 11 and 13 are the fast ones.
7. Try one student path with a short line first.

## If you would rather use the official page

Both ways come from reading the source. **Neither has been tried.**

**Browser on the Driver Hub.** Start the official tuner, open a browser on the Driver Hub and go to `http://192.168.43.1:10158`. Unknown: whether the Driver Hub has a browser that can show it, and whether leaving the Driver Station app stops the OpMode.

**USB cable from the laptop.** Forward both ports, then open `http://localhost:10158`:

    adb forward tcp:10158 tcp:10158
    adb forward tcp:12649 tcp:12649

Keep the cable clear of the wheels.

Why a dropped connection loses the run, in `com.pedropathing:tuning` (AutoTune commit `60a332b`): `WebSocketServer.onClose` calls `release()`, which calls `abortSession()`, which calls `TuningSession.abort(activeSession)`. `TuningSession.runProcedure` sends the results with `client.complete(...)` only after `procedure.execute()` returns.

## Still unknown

- The motor names, the drivetrain and the pods on the school robots.
- What the teacher allows for shared code and AI help. Ask before handing this out.

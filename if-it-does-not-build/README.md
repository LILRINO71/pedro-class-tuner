# If the kit does not build

Your Quickstart is older than the kit. The easy fix is to download the newest [Pedro Quickstart](https://github.com/Pedro-Pathing/Quickstart) and put the kit and your own files in that.

To keep the project you have, follow these steps. They were checked on Quickstart v3.0.2. Older Pedro 3 versions are not checked, and Pedro 2 will not work.

1. Make a copy of the project first.
2. In `build.dependencies.gradle`, change the two Pedro lines to these:

       implementation 'com.pedropathing:revhub:3.0.2'
       implementation 'com.pedropathing:tuning:1.0.3'

3. Copy the files in `procedures` over the ones in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures`.
4. Press Sync in Android Studio. It needs internet once to download the new versions.

The files in `procedures` are the official ones from Quickstart commit `d06a187`, not changed. Their license is in `QUICKSTART-LICENSE.txt`.

#!/bin/bash
# Builds the kit inside a clean official Quickstart and runs the tests. Then it makes the zip from the
# last commit and checks that the zip builds in the older Quickstart v3.0.2 with if-it-does-not-build.
# Usage: tools/check.sh [work folder]      Needs git, JAVA_HOME (17 or newer) and ANDROID_HOME.
set -euo pipefail
COMMIT=d06a187
KIT="$(cd "$(dirname "$0")/.." && pwd)"
WORK="${1:-$KIT/build}"
QS="$WORK/quickstart"

if [ ! -d "$QS/.git" ]; then
  git clone -q https://github.com/Pedro-Pathing/Quickstart "$QS"
fi
git -C "$QS" checkout -q -f "$COMMIT"
git -C "$QS" clean -q -fd TeamCode/src
echo "Quickstart $(git -C "$QS" log -1 --format='%h %ad')"
grep -E "pedropathing:|RobotCore:" "$QS/build.dependencies.gradle"

cp -r "$KIT/TeamCode/src" "$QS/TeamCode/"
cd "$QS"
./gradlew :TeamCode:assembleDebug --max-workers=3 --console=plain -q
ls -l TeamCode/build/outputs/apk/debug/*.apk

mkdir -p TeamCode/src/test
cp -r "$KIT/tests/java" TeamCode/src/test/
cat >> TeamCode/build.gradle <<'G'

android.testOptions.unitTests.returnDefaultValues = true
android.testOptions.unitTests.all { testLogging { events 'passed', 'failed', 'skipped'; showStandardStreams = true; exceptionFormat = 'full' } }
dependencies { testImplementation 'junit:junit:4.13.2' }
G
./gradlew :TeamCode:testDebugUnitTest --max-workers=3 --console=plain --rerun-tasks -q
echo "ALL TESTS PASSED"

cd "$KIT"
git diff --quiet HEAD || { echo "Commit your changes first. The zip is made from the last commit."; exit 1; }
git archive --format=zip --prefix=pedro-class-tuner/ -o pedro-class-tuner.zip HEAD README.md TeamCode if-it-does-not-build
ls -l pedro-class-tuner.zip

rm -rf "$WORK/unzipped"
mkdir "$WORK/unzipped"
unzip -q pedro-class-tuner.zip -d "$WORK/unzipped"
git -C "$QS" checkout -q -f v3.0.2
git -C "$QS" clean -q -fd TeamCode/src
cp -r "$WORK/unzipped/pedro-class-tuner/TeamCode" "$QS/"
cp "$WORK"/unzipped/pedro-class-tuner/if-it-does-not-build/procedures/*.java "$QS/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/procedures/"
sed -i 's/revhub:3.0.1/revhub:3.0.2/; s/tuning:1.0.1/tuning:1.0.3/' "$QS/build.dependencies.gradle"
cd "$QS"
./gradlew :TeamCode:assembleDebug --max-workers=3 --console=plain -q
echo "THE ZIP BUILDS IN QUICKSTART v3.0.2"

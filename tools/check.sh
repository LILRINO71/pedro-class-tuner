#!/bin/bash
# Copies this project to a work folder, adds the test files, builds the app and runs the tests.
# Then it makes the zip from the last commit and builds the zip with gradlew.bat, like a Windows laptop.
# Usage: tools/check.sh <new work folder> [--no-zip]      Needs JAVA_HOME (17 or newer) and ANDROID_HOME.
set -euo pipefail
KIT="$(cd "$(dirname "$0")/.." && pwd)"
WORK="${1:?Give a new work folder}"
mkdir "$WORK" "$WORK/app"

cd "$KIT"
git ls-files -co --exclude-standard | while read -r file; do
  if [ -f "$file" ]; then mkdir -p "$WORK/app/$(dirname "$file")"; cp "$file" "$WORK/app/$file"; fi
done
cd "$WORK/app"
cp tests/students/* TeamCode/students/
mkdir -p TeamCode/src/test
cp -r tests/java TeamCode/src/test/
cat >> TeamCode/build.gradle <<'G'

android.testOptions.unitTests.returnDefaultValues = true
android.testOptions.unitTests.all { testLogging { events 'passed', 'failed', 'skipped'; showStandardStreams = true; exceptionFormat = 'full' } }
dependencies { testImplementation 'junit:junit:4.13.2'; testImplementation 'org.json:json:20240303' }
G
./gradlew :TeamCode:assembleDebug :TeamCode:testDebugUnitTest --continue --max-workers=3 --console=plain
ls -l TeamCode/build/outputs/apk/debug/*.apk
echo "APP BUILT AND ALL TESTS PASSED"
[ "${2:-}" != "--no-zip" ] || exit 0

cd "$KIT"
[ -z "$(git status --porcelain)" ] || { echo "Commit your changes first. The zip is made from the last commit."; exit 1; }
git archive --format=zip --prefix=pedro-class-project/ -o pedro-class-project.zip HEAD
ls -l pedro-class-project.zip
mkdir "$WORK/unzipped"
unzip -q pedro-class-project.zip -d "$WORK/unzipped"
cd "$WORK/unzipped/pedro-class-project"
MSYS_NO_PATHCONV=1 cmd /c ".\\gradlew.bat :TeamCode:assembleDebug --max-workers=3 --console=plain -q"
ls -l TeamCode/build/outputs/apk/debug/*.apk
echo "THE ZIP BUILDS BY ITSELF"

#!/bin/sh
# Run from anywhere with a JDK (11 or newer). No Android SDK, robot, or network required.
set -eu
cd "$(dirname "$0")/.."
src=TeamCode/src/main/java/org/firstinspires/ftc/teamcode
out=build/drive-tests
mkdir -p "$out"
javac --release 8 -Xlint:all,-options -Werror -d "$out" \
    "$src/DriveConstants.java" "$src/DriversWish.java" "$src/CrabDrive.java" "$src/DriveController.java" \
    "$src/DriveTrace.java" "$src/VelocityPidf.java" tools/DriveChecks.java tools/VelocityChecks.java
java -ea -cp "$out" org.firstinspires.ftc.teamcode.DriveChecks
java -ea -cp "$out" org.firstinspires.ftc.teamcode.VelocityChecks

# Optional port checks use the same FTC interfaces Gradle downloaded for the Android build.
if [ "${1:-}" = "--sdk" ]; then
    version=$(sed -n "s/.*org.firstinspires.ftc:RobotCore:\([^']*\)'.*/\1/p" build.dependencies.gradle)
    api=$(awk '$1 == "compileSdkVersion" { print $2; exit }' build.common.gradle)
    sdk=${ANDROID_HOME:-${ANDROID_SDK_ROOT:-$HOME/Android/Sdk}}
    android="$sdk/platforms/android-$api/android.jar"
    cache="${GRADLE_USER_HOME:-$HOME/.gradle}/caches/modules-2/files-2.1/org.firstinspires.ftc"
    if [ ! -f "$android" ]; then
        echo "Set ANDROID_HOME to the SDK containing Android $api." >&2
        exit 1
    fi
    for lib in RobotCore Hardware; do
        set -- "$cache/$lib/$version"/*/"$lib-$version.aar"
        if [ ! -f "$1" ]; then
            echo "Build TeamCode first to download $lib $version." >&2
            exit 1
        fi
        unzip -p "$1" classes.jar > "$out/$lib.jar"
    done
    cp="$out:$out/RobotCore.jar:$out/Hardware.jar:$android"
    javac --release 8 -Xlint:-options -cp "$cp" -d "$out" "$src/DriveHardware.java" "$src/Super_OpMode.java" tools/HardwareChecks.java
    java -ea -cp "$cp" org.firstinspires.ftc.teamcode.HardwareChecks
fi

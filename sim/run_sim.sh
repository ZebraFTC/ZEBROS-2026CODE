#!/usr/bin/env bash
# Builds and runs the Zebros auto simulator. Needs Java 8+ (and Python + matplotlib for the plot).
# It copies the real auto files from TeamCode, points their System.nanoTime() calls at simulated time,
# and compiles them against the fake FTC classes in this folder. Nothing in TeamCode is changed.
#
#   bash run_sim.sh                          build only
#   bash run_sim.sh one out.json [options]   one run. Options look like sim.red=false or auto.TURRET_SIGN=-1
#   bash run_sim.sh mc out.json 300          300 runs with random robot and field variation
#   python3 plot.py out.json plot.png     picture of a "one" run
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
TEAMCODE="${TEAMCODE:-$HERE/../TeamCode/src/main/java/org/firstinspires/ftc/teamcode}"
BUILD="${TMPDIR:-/tmp}/zebros-sim-build"   # outside the repo so nothing gets committed by accident
rm -rf "$BUILD" && mkdir -p "$BUILD/src" "$BUILD/classes"

for f in ZebrosAutoBase.java ZebrosAutoRed.java ZebrosAutoBlue.java \
         ZebrosAutoV4Base.java ZebrosAutoV4Red.java ZebrosAutoV4Blue.java \
         ZebrosOdoAutoBase.java ZebrosOdoAutoRed.java ZebrosOdoAutoBlue.java AutoRed.java ZebrosOdometryDriveTest.java \
         Mechanisms/ShooterFeeder.java Mechanisms/HiveTagCamera.java odometry/*.java; do
  for g in "$TEAMCODE"/$f; do
    sed 's/System\.nanoTime()/zsim.SimClock.nanoTime()/g' "$g" > "$BUILD/src/$(basename "$g")"
  done
done
cp "$TEAMCODE/Mechanisms/ADRC_driver.java" "$BUILD/src/"

javac -nowarn -d "$BUILD/classes" "$HERE"/*.java "$BUILD"/src/*.java

if [ $# -gt 0 ]; then
  java -cp "$BUILD/classes" zsim.Runner "$@"
fi

#!/usr/bin/env bash
# Everything, in the order it depends on.
#
#   ./run_all.sh          full pipeline: check -> test -> measure -> build -> render
#   ./run_all.sh quick    same, but a short measurement (for iterating)
#
# The order IS the dependency chain: config validates, tables are generated from
# config, tests run against those generated tables, the micro:bit programs are
# built from the same sources the tests just exercised, and only then is
# anything rendered. A failure at any stage stops the run.

set -euo pipefail
cd "$(dirname "$0")"

MODE="${1:-full}"
if [ "$MODE" = "quick" ]; then
  EPISODES=100
else
  EPISODES=400
fi

hr() { printf '\n\033[1m== %s\033[0m\n' "$1"; }

hr "1. config validates"
python3 sim/config.py

hr "2. regenerate robot/rules.py tables from config"
# rules.py bakes the topology in as literals, because MakeCode has no imports.
# So a config edit does NOT reach the robot until this has run.
python3 -m sim.gen_rules

hr "3. module tests"
python3 -m sim.test_dynamics
python3 -m sim.test_mat

hr "4. rules + demo behaviour"
python3 -m sim.test_rules

hr "5. build the three micro:bit programs (dialect gate)"
python3 robot/build.py

hr "6. static gate on the built programs"
python3 robot/test_robot.py

hr "6b. the radio protocol, round-tripped in CPython"
# proto.py is the one file whose correctness depends on division semantics --
# bare / is float division in CPython and the whole radio layer dies silently.
python3 robot/test_proto.py

hr "6c. drive.py on a fake robot"
# The static gate proves the names resolve. It cannot notice that the position
# estimate jumps backwards when the car slows down, or that one crossing gets
# taken forty times. This drives a fake robot with a clock we control.
python3 robot/test_drive.py

hr "7. measure the shipped rules"
python3 -m sim.measure --episodes "$EPISODES" --csv plots/measure.csv

hr "8. render, at real speed"
python3 sim/visualize.py --seed 3 --out plots/pursuit_demo.gif

hr "9. export the scrubbable player"
# Picks which runs to show BY MEASUREMENT rather than by hardcoded seed, so the
# exported episodes always represent whatever rules.py currently does.
python3 -m sim.export_player --scan "$EPISODES"

hr "10. check the player reads nothing that is not there"
# The page is hand-written HTML against generated data and nothing connected the
# two. A caption quoting a threshold that had been deleted from the exporter threw
# on undefined, and because a throw abandons the rest of the script, the canvas was
# never sized: the whole mat drew into the top-left corner at one pixel per inch and
# the player looked like an empty navy field. Silent, and no gate saw it.
python3 -m sim.check_player

hr "DONE"
echo "  plots/player.html        scrubbable episode player, self-contained"
echo "  plots/pursuit_demo.gif   the demo, played back 1:1 with real time"
echo "  plots/measure.csv        per-run results"
echo "  robot/build/cop.py       paste into MakeCode -> both cop micro:bits"
echo "  robot/build/robber.py    paste into MakeCode -> both robber micro:bits"
echo "  robot/build/base.py      paste into MakeCode -> the 5th micro:bit"
echo
echo "  Still uncalibrated, and the demo depends on them:"
echo "    robot_tuning.SPEED_PCT       motor % -> in/s"
echo "    robot_tuning.LINE_TAPE_VALUE  which sensor bit means ON THE TAPE -- hold B at"
echo "                                 power-on for the self-test. Wrong, and the"
echo "                                 follower steers off the road."
echo "    bank.BANK_EXIT_TURN_SIGN     which way the robber swings off the building"
echo "    turning.PIVOT_RATE_DPS       deg/s in a pivot -- sets what EVERY turn costs,"
echo "                                 and the chase turns constantly"
echo "    turning.BANK_EXIT_MS         bank building to the white line"

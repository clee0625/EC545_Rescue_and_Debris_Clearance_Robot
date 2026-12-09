#!/usr/bin/env bash
# update_code.sh - refresh real_demo/early_v0-v6/ from the source files (the sources stay the originals: edit THOSE, then run this)
# Run from anywhere:  bash real_demo/early_v0-v6/update_code.sh
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
cp "$REPO"/simulation/mission/{clear_lane_v0,clear_lane_v2,clear_lane_v4,clear_lane_v5,clear_lane_v5b,clear_lane_v6,pick,gaze,park_table,survey_lidar}.py "$HERE"/
cp "$REPO"/real_demo/robot_home/{jog,servo_check}.py "$HERE"/
cp "$REPO"/real_demo/robot_home/perception/{lane_detect,estimate,estimate_once,approach_pick,policy_node}.py "$HERE"/
echo "real_demo/early_v0-v6 refreshed from simulation/mission and real_demo/robot_home ($(date +%F))"

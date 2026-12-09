# real_demo/early_v0-v6: everything that ran on the real LanderPi on 2026-11-20

One flat folder with all the code tested on the robot that day, so it can be copied to the robot in one step and run
from one place. All imports resolve inside this folder.

**These are copies.** The originals stay in `simulation/mission/` and `real_demo/robot_home/` (+ `perception/`): edit
the originals, then refresh this folder with `bash real_demo/early_v0-v6/update_code.sh`. Only `pose_check.py`,
`speed_test.py`, `time_stride.py` and `update_code.sh` live here only.

| File | What it is | Moves | Result 2026-11-20 |
|---|---|---|---|
| `clear_lane_v5.py` | v4 + fixes from 2026-11-22 (speed floor, cruise blind guard, wrist direction, lane margin, grip 410, `--park`). See `real_demo/RESULTS_2026-11-22.md` | wheels + arm | **2026-11-22: 3/3 cubes cleared and parked, 1 min 39 s** |
| `clear_lane_v5b.py` | v5 + lane memory fixed (the robot left the lane on the right, run 22:40) + all-yellow floor (`LANE_COLOR=yellow`: a cross line within 1.0 m of the start is the start line, not the target). See `real_demo/RESULTS_2026-11-22.md` | wheels + arm | **2026-11-22 22:53: 3/3 cubes cleared and parked on the all-yellow lane, body stayed in the lane (one run)** |
| `clear_lane_v6.py` | v5 + one maths thread (`OPENBLAS_NUM_THREADS=1`), approach frames no longer thrown away, re-aim only when needed, moving approach down to 3 cm from the pick spot while the cube is seen (`--final15` = as v5). See `real_demo/RESULTS_2026-11-22.md`, evening | wheels + arm | 2026-11-22 22:21, one run: 3/3 cubes and parked, no time saved yet |
| `clear_lane_v4.py` | Clear-the-lane mission for the real robot (live grab, re-find, back-up, stop after 3 cubes, recording). See `simulation/README.md`, v4 | wheels + arm | **3/3 cubes cleared, ~2 min, `--speed 0.75`** (look-after-place added afterwards, not run yet) |
| `clear_lane_v2.py` | Continuous version (sim-tuned) | wheels + arm | At full speed hit the blue cube, missed the green one (vision 1-2 s behind) |
| `clear_lane_v0.py` | Step-and-look version | wheels + arm | Cleared the cubes; didn't stop at the target (purple not detected) |
| `pick.py`, `gaze.py`, `park_table.py`, `survey_lidar.py` | Mission helpers (IK pick/place, camera aim, odometry go-to, robot node) | - | used by the missions |
| `lane_detect.py` | Lane / target detection from the arm camera | nothing | Lane found (width 0.34 m); purple not detected; 0.9-1.8 s per frame on the Pi |
| `estimate.py`, `estimate_once.py` | Cube estimate from RGB + depth; one-shot check | nothing | Blue cube at 30.6 cm: 27.7 x 25.8 x 29.4 mm |
| `jog.py`, `servo_check.py` | Arm jog / pose replay; servo read-back (position + temperature only) | arm | used for `go home` and the grab read-back |
| `pose_check.py` | Arm through the two sideways place poses (HARDWARE_TEST Phase 3) | arm | Pass |
| `speed_test.py` | Slowest speed the wheels really move at | wheels | Not run yet (needed: `--speed 0.5` stalled on a low battery) |
| `time_stride.py` | Vision time at full vs every 2nd pixel, on saved `lane_frames/` | nothing | On the 2026-11-20 lane frames (laptop): lane 2-3x faster, width within 1 mm |
| `approach_pick.py` | Taught pick + `--wheel-test x / y` (5 cm) | wheels + arm | Wheel tests skipped |
| `policy_node.py` | EC601: ft5 grasp policy (ONNX) in shadow mode | arm only with `-p shadow:=false` | Shadow run: model loads; ~3 steps/s (needs 30); see EC601 notes |

## Copy to the robot and run

**Where:** laptop WSL on the robot's `HW-` hotspot, then the Pi, then the container

1. Laptop:
```bash
cd /mnt/c/isaacsim/EC545/real_demo
scp -r code pi@192.168.149.1:~/ec545_code
ssh pi@192.168.149.1
```
2. Pi:
```bash
docker cp ~/ec545_code MentorPi:/home/ubuntu/
docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh
```
3. Container (check the board and start the IK service first: `real_demo/README.md`, troubleshooting):
```bash
cd ~/ec545_code
python3 clear_lane_v4.py --real --dry
python3 clear_lane_v4.py --real --speed 0.75
```
Logs (`clear_lane_v4_*.csv`) and snapshots (`rec_v4_*/`) are written next to the script, in `~/ec545_code`.
`policy_node.py` also needs `policy_ft5.onnx` + `policy.onnx.data` (SCC `camrl/ft5/exported/`) next to it; they are not
in the repo.

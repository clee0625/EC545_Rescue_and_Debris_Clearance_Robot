# EC545 simulation: LanderPi in Isaac Sim

Owner: Cheongjae Lee (CJ). Draft 2026-11-18. Code taken from the EC601 ManiMo repo (`SPRINT3/`, private) and focused on the EC545 side: **movement, task scheduling and perception**.
The simulated LanderPi uses the **same ROS 2 topics and services as the real robot**, so the code that drives the sim can drive the real robot too.

> This repo is private. `isaacsim/robots/` and `hiwonder_msgs_src/` are derived from Hiwonder's LanderPi files (license not checked). Keep them out of public repos.

## What's here

| Folder | What it does |
|---|---|
| `isaacsim/` | `LanderPi.usd` (robot + Aurora930 camera + 2-D lidar + IMU) and the robot payloads it loads (`robots/`). Keep both together; the scene loads `./robots/...` |
| `ros2_bridge/` | Sim-side ROS 2 nodes, started together by `landerpi_sim.launch.py`: wheel/arm/gripper bridge, lidar range filter + Hiwonder's lidar filter, and `/kinematics/set_pose_target` (re-implements Hiwonder's IK, which is compiled for ARM only) |
| `mission/` | EC545 clear-the-lane missions `clear_lane_v0.py` … `clear_lane_v3.py` (see below), and the earlier table mission `landerpi_mission.py` (lidar finds tables, the arm camera finds the blue cube, then approach → pick → tray → drive → place) |
| `scene_setup/` | Run in Isaac Sim's **Script Editor**: ROS 2 joint graph, sensor graph, gripper fix, random tables + cube (`generate_mission_env.py`) |
| `tools/` | `arm_pose.py` (move arm/gripper), `mecanum_drive_test_ros.py` (drive test), `drive_diag.py`, `cube_truth.py` (true cube pose, Script Editor) |
| `hiwonder_msgs_src/` | Hiwonder message packages (`servo_controller_msgs`, `kinematics_msgs`) to build in WSL |
| `docs/SETUP_laptop.md` | Full first-time laptop setup (Isaac Sim, WSL, ROS 2 Jazzy, Zenoh, LanderPi import) |
| `docs/SCC_IsaacSim_GUI_HANDOFF.md` | Isaac Sim GUI on BU SCC, for laptops without an NVIDIA RTX GPU |

## Two ways to run it

| | A. Laptop (main path) | B. BU SCC OnDemand Desktop |
|---|---|---|
| Needs | Windows + NVIDIA RTX GPU, Isaac Sim 6.2, WSL Ubuntu 24.04 + ROS 2 Jazzy + Zenoh | SCC account in project `ece601` |
| Gives you | Full loop: scene + ROS 2 bridge + mission | Scene in the GUI: inspect, edit, play physics |
| ROS 2 / mission | Works (CJ's laptop) | **Not set up yet.** A ROS 2 container exists (`users/clee0625/ros/isaaclab_ros.sif`), but the bridge test on SCC isn't done |

## A. Laptop

### One-time setup

Try `docs/SETUP_laptop.md` first. It's written for Isaac Sim at `C:\isaacsim`; CJ now uses **6.2 at `C:\isaacsim-6.2`** (6.1 still works). Then:

1. Clone this repo somewhere Isaac Sim can read, e.g. `C:\isaacsim\EC545` (WSL: `/mnt/c/isaacsim/EC545`).
2. Install the lidar filters and Hiwonder's source (the launch file reads Hiwonder's lidar config from `~/LanderPi/src/peripherals/config/lidar_filters_config_ms200.yaml`):

```bash
sudo apt install -y ros-jazzy-laser-filters
cd ~ && git clone --depth 1 https://github.com/Hiwonder/LanderPi.git
ls ~/LanderPi/src/peripherals/config/lidar_filters_config_ms200.yaml
```

3. Build the Hiwonder message packages once:

```bash
mkdir -p ~/hiwonder_msgs_ws/src
cp -r /mnt/c/isaacsim/EC545/simulation/hiwonder_msgs_src/* ~/hiwonder_msgs_ws/src/
cd ~/hiwonder_msgs_ws && colcon build
```

### Every time (one Windows prompt + three WSL terminals)

1. **WSL:** sync the clock (WSL drifts ahead of Windows):

```bash
sudo date -s "$(powershell.exe -NoProfile -c 'Get-Date -Format o' | tr -d '\r')"
```

2. **WSL terminal 1:** Zenoh router. Leave it running.

```bash
env -u ZENOH_CONFIG_OVERRIDE ros2 run rmw_zenoh_cpp rmw_zenohd
```

3. **Windows Command Prompt:** Isaac Sim. Start it from the repo folder (starting from System32 gave a write-permission error):

```bat
set RUST_LOG=off
cd C:\isaacsim\EC545\simulation
C:\isaacsim-6.2\isaac-sim.bat
```

   Wait for "app ready" → **File → Open** `isaacsim\LanderPi.usd` → **Play**. The **ROS 2 Bridge** extension must be on (Window → Extensions → search "ros2").

4. **WSL terminal 2:** sim-side nodes. Restart this after every Stop → Play, because the bridge remembers its last arm target.

```bash
source ~/hiwonder_msgs_ws/install/setup.bash
cd /mnt/c/isaacsim/EC545/simulation/ros2_bridge
ros2 launch ./landerpi_sim.launch.py
```

5. **WSL terminal 3:** check, then run something:

```bash
source ~/hiwonder_msgs_ws/install/setup.bash
ros2 topic list --no-daemon
cd /mnt/c/isaacsim/EC545/simulation/tools && python3 arm_pose.py home
cd /mnt/c/isaacsim/EC545/simulation/mission && python3 landerpi_mission.py
```

If the scene has no tables or cube: Stop the sim, open **Window → Script Editor**, run `scene_setup/generate_mission_env.py`, then Play. Running it again makes a new random layout.

### Main ROS 2 interfaces (same names as the real LanderPi)

| Use | Topic / service |
|---|---|
| Drive | `controller/cmd_vel` |
| Arm / gripper | `/servo_controller`, `/joint_controller`, `/kinematics/set_pose_target` |
| Joint feedback | `/controller_manager/joint_states` |
| Lidar | `/scan_raw` → `/scan` |
| Camera | `/ascamera/camera_publisher/{rgb0,depth0}/...` (640×400) |
| IMU | `/ros_robot_controller/imu_raw` |

Real robot only (measured 2026-11-16): the drive topic there is `/controller/cmd_vel`, and `/controller_manager/servo_states` shows **commanded**, not measured, positions.

## B. BU SCC (scene in the GUI, no ROS 2 yet)

Follow `docs/SCC_IsaacSim_GUI_HANDOFF.md` (written for teammates' AI agents too). Then copy this `simulation/isaacsim/` folder (scene + `robots/`, about 9 MB) into your SCC user folder and open `LanderPi.usd` with **File → Open**.

## EC545 arena (debris-clearing lane)

`scene_setup/build_arena.py` builds the RASTIC lane around the robot: blue lane lines (1.95 m long, 39–41 cm wide), the purple/blue target box at the end (40 cm long, 33–41 cm wide), a green distractor line, and three 30 mm cubes at random spots inside the lane.

**Where:** Isaac Sim, with `isaacsim/LanderPi.usd` open and the simulation **stopped**

**Steps:**

1. Try **File → Save** once, so the script knows where to write `arena_truth.json`.
2. **Window → Script Editor** → open `scene_setup/build_arena.py` → **Run**.
3. Press **Play**. Each run gives new cube spots and a small random shift and turn of the lane (`SEED = <number>` repeats one layout).

`arena_truth.json` (written next to the scene) holds the true lines, target box and cube positions in world coordinates. Use it to score lane and cube detection automatically.

Values marked "choice" in the script (tape widths, start distance, cube colours, green line position) are placeholders until measured.

**No-tape debris band (test for `clear_lane_v3.py`):** set `TAPE = False` (with `FIELD = True`) at the top of the script. It then draws no tape and places a dense band of cubes across the robot's way: `FIELD_N = (50, 65)` cubes, 0.45–1.30 m ahead (`BAND_NEAR`, `BAND_DEPTH`), 2.5 m wide (`BAND_HALF_W`), cube centres ≥ 7 cm apart. One hidden straight 40 cm crossing (−30° to +30°, every 10°) keeps only `ROUTE_CUBES = (4, 6)` cubes, and every route more than 10° away from it has at least `ROUTE_MARGIN = 3` more, so the cheapest route is not an empty, visible lane. `arena_truth.json` gets a `route` entry (best heading, cubes per route, band edges). The band ends at 1.30 m because `estimate.py` ignores points more than 1.5 m from the camera (`MAX_RANGE`). Set `TAPE = True` again for the lane.

The script draws no floor of its own (`FLOOR_PATCH = False`): give the ground plane a beige material for the tile look. The ground plane in `LanderPi.usd` is about 7.5 mm below z = 0 (the robot drops onto it on Play). The script looks for a ground-plane prim and puts the tape on it, otherwise it uses `GROUND_Z = -0.0075` (measured from the wheels with `scene_setup/check_wheel_contact.py`). It prints which height it used.

### Start in the real robot's home pose

`scene_setup/set_home_pose.py` sets the arm's default to the real boot pose (servos 500 / 730 / 130 / 100 / 500), so the camera sees what the real one sees at start. Run it once in the Script Editor with the simulation stopped, then **File → Save**. Check on Play that the arm looks like the real boot pose. The joint directions in sim aren't verified yet; if a joint bends the wrong way, flip its `SIGN` in the script. To move there later: `python3 tools/arm_pose.py boot` (`home` is still all 500, straight up).

### Lane detection (camera only, listens only)

`real_demo/robot_home/perception/lane_detect.py` finds the blue lane lines, the purple target crossing and the blue start line from the arm camera. It prints the lane offset, heading and width and the distance to the target line, and ignores green tape. It's the same file on the sim and the real robot, and needs the same TF as `estimate_once.py`.

**Where:** WSL terminal 3, sim playing, bridge running

**Steps:**

1. Try:
```bash
source ~/hiwonder_msgs_ws/install/setup.bash
cd /mnt/c/isaacsim/EC545/real_demo/robot_home/perception
RUST_LOG=off python3 lane_detect.py --sim-time --truth /mnt/c/isaacsim/EC545/simulation/isaacsim/arena_truth.json --save lane_frames
```
2. Read the `vs ground truth` lines: `ok` or `CHECK` per value. The check assumes the robot hasn't moved since `build_arena.py` ran (else add `--robot-world X Y YAW_DEG`).
3. `lane_frames/lane_<time>_overlay.png` shows what was detected (blue tape yellow, purple white, green black).

Offline test, no sim needed: `python3 test_lane.py` (19/19 synthetic cases pass, 2026-11-19: lane in three camera poses, plus which cube the mission takes). In sim on 2026-11-19 it matched the ground truth within 1 mm and 0.05°.

### Clear-the-lane mission (sim first)

State-by-state description (for the EC545 FSM): `mission/FSM_v5.md` (v5, the version on the robot: diagram, states, failure paths); `mission/FSM.md` covers v2.

**v3 (`clear_lane_v3.py`): works without lane tape.** At its first look: tape seen → runs like v2 (lane mode). No tape → **corridor mode**, built to cross a dense debris band to the far side:

1. **SURVEY:** robot still, the arm camera looks at 5 floor points (0.7 m ahead, turntable at −50°, −25°, 0°, +25°, +50°) and maps every cube into odometry. It uses `real_demo/robot_home/perception/estimate_all.py` (every cube of each colour per frame; `estimate.py`, which keeps only the largest blob per colour, is unchanged). Cubes cut by the image edge are skipped; same-colour sightings within 5 cm are merged.
2. **CHOOSE:** counts the cubes reaching into each straight 40 cm route from −30° to +30° (every 10°) and takes the one with the fewest; ties → the smaller turn (= the shorter crossing).
3. **CLEAR:** turns in place to that heading, drives straight along the 40 cm corridor (body kept inside it) and moves every cube that reaches into it to just outside its nearer edge.
4. **GOAL:** after 1 m with no cube in the corridor, it makes sure it is 0.30 m past the farthest cube mapped on the route and stops there (the far side). A target marker, if seen (purple crossing line for now; the real marker is a team decision), wins. It no longer drives back to the start.

`--truth <path>/arena_truth.json` checks the choice against `build_arena.py`'s hidden cheapest route and scores the survey map (found / missed / extra, position error).

Sim result 2026-11-19 (64-cube band): survey mapped 63 of 64 cubes, 0 false, error mean 0.2 cm / max 1.1 cm, 4.8 s sim time; chose +20° (6 cubes), correct per the truth file; cleared the route. Before `estimate_all.py` the same survey mapped 10 of 64 and chose the wrong route.

Open points from CJ's run (2026-11-19):
- **Drives too far past the band:** it waits for 1 m with no cube before stopping (`NO_CUBE_DIST`), about 0.7 m past the band. To do: stop as soon as it is `CROSS_MARGIN` past the farthest mapped cube and nothing is seen ahead.
- **Clears cubes it could drive around:** any cube touching the straight 40 cm corridor is removed, even where the robot (≈17 cm wide) could weave through a gap. To decide: is the goal a cleared 40 cm path (current behaviour), or getting the robot across with the least clearing (needs a path planner on the survey map)?
- The FSM write-up (`mission/FSM.md`) covers v2 only.

Try it:
```bash
RUST_LOG=off python3 clear_lane_v3.py --dry --truth ../isaacsim/arena_truth.json   # survey + choice, wheels don't move
RUST_LOG=off python3 clear_lane_v3.py --truth ../isaacsim/arena_truth.json         # full run (Ctrl+C stops the wheels)
```

**v4 (`clear_lane_v4.py`): v2 made to work on the real robot.** First real run 2026-11-20: **3/3 cubes cleared, `DONE` in ~2 min at `--speed 0.75`.** Not run in sim yet. Why v2 failed on the robot: the Pi processes one camera frame in 0.9–1.8 s (sim ~0.1 s), so v2 judged cube distances from frames 25–50 cm out of date, handed over to the arm too late and hit cubes. Changes from v2:

1. **Faster vision:** every 2nd pixel (`VISION_STRIDE = 2`): lane detection 3–6× faster on real frames, cube positions unchanged within 1 mm.
2. **Lag compensation:** each cube is put into odometry with the robot pose at the frame's time; its distance is recomputed from the current pose 20× a second. Hand-over to arm tracking at 0.65 m (`HANDOFF_X`, v2 0.42 m).
3. **Camera still when measuring:** on the real robot the joint states are *commanded* positions, so frames taken while the arm moves get a wrong camera pose. While closing in, the arm re-aims at most once a second and frames taken during a re-aim are ignored. Approach/carry slower (`V_TRACK` 0.12 m/s).
4. **Live grab:** the moving approach stops 10 cm from the pick spot; then still → aim the camera → fresh frame → correct the base, until the cube is within 1.2 cm of the grasp spot (v0's method, which worked on the robot). Then grasp.
5. **Re-find and back up:** a missed aimed look tries a wide look from the boot pose; if the cube is closer than 0.30 m and not in view, back up 8 cm (twice at most); still lost, no IK, or not settled → back to LOOK (no abort).
6. **Look after place:** arm home (waited for) + a still LOOK before cruising on (`LOOK_AFTER_PLACE`; **added after the 3/3 run, not run yet**).
7. **Stop after N cubes** (`--cubes 3`, default); the purple target/PARK is off unless `--park`.
8. **Recording:** `rec_v4_<time>/` next to the log: approach / live / hand-over / grab frames (png + npz with camera pose, robot pose, cube estimate) + `snapshots.csv`. With `--real`, servos 1–5 are read once at each grab (position + temperature only) and commanded vs real pulses are logged. `--no-rec` turns it off.

Real robot (container; the IK service must be running, see `real_demo/README.md`):
```bash
cd ~/ec545/simulation/mission
python3 clear_lane_v4.py --real --dry          # one LOOK, nothing moves
python3 clear_lane_v4.py --real --speed 0.75   # 0.5 stalled the wheels on a low battery
```

**v5 (`clear_lane_v5.py`): v4 plus fixes from the real runs of 2026-11-22.** Last real run: **3/3 cubes cleared and parked in the target box in 1 min 39 s** (`--park`, `--speed 0.75`). Not run in sim. Speed floor in go-to moves on the real robot, wider pick tolerance, earlier stopped looks, cruise blind guard, wrist direction mirrored on the real robot, 3.5 cm lane margin, gripper close 410 with a read-back, `--park` back. Full list, run table and what the logs showed: `real_demo/RESULTS_2026-11-22.md`.

```bash
python3 -u clear_lane_v5.py --real --speed 0.75 --park
```

**v5b (`clear_lane_v5b.py`): v5 plus the lane-memory fix and the all-yellow floor rule.** Real robot 2026-11-22 22:53: 3/3 cubes and parked on the yellow lane, body inside the lines (one run). Not run in sim.

```bash
LANE_COLOR=yellow python3 -u clear_lane_v5b.py --real --speed 0.75 --park
```

`LANE_COLOR=yellow` (read by `lane_detect.py`) makes the lane's side lines yellow tape; unset = blue as before.

**v6 (`clear_lane_v6.py`): v5 plus four changes from the evening runs of 2026-11-22.** One real run (22:21): 3/3 cubes and parked, no time saved yet. Not run in sim. One maths thread
(`OPENBLAS_NUM_THREADS=1`, set in the file), approach frames are no longer thrown away, the arm re-aims only when the cube
leaves the middle of the view, and while the cube is being seen the moving approach carries on to 3 cm from the pick spot
(`--final15` = stop at 15 cm as v5). Offline check of the approach with a fake robot (no ROS):
`python3 approach_offline_check.py . ../../real_demo/robot_home/perception clear_lane_v6.py 0.7 0.4`. Details:
`real_demo/RESULTS_2026-11-22.md`, evening session.

```bash
python3 -u clear_lane_v6.py --real --speed 0.75 --park
```

`mission/clear_lane_v2.py` (v2, as v1 but faster wheels, vision in its own thread, direct place), `mission/clear_lane_v1.py` (v1, continuous: base and arm move together, wrist turned to grip the cube's faces) and `mission/clear_lane_v0.py` (v0, step-and-look: stop, look, move) drive down the lane, takes each cube that sits inside the lane and puts it just outside the lane line nearer to the robot (the arm reaches sideways), then looks again from where it is and goes straight to the next cube, and stops in the target box. The robot's body never leaves the lane: every drive goal is clamped so its footprint stays inside the lane lines, parallel to the lane. The arm camera tracks the cube during the approach and watches the drop spot while carrying. States: LOOK → CRUISE (continuous driving, steering from every frame) / APPROACH (arm tracks the cube, stop-and-look) → PICK → PLACE → … → PARK → DONE; `--steps` gives the old stop-and-go FOLLOW, each printed and logged to `mission/clear_lane_v<version>_<time>.csv`. Refuses the real robot unless `--real` is given.

**Where:** WSL terminal 3, with the arena built, sim playing and `landerpi_sim.launch.py` running

**Steps:**

1. Try a dry run first. It does one look and prints what it would do; nothing moves:
```bash
source ~/hiwonder_msgs_ws/install/setup.bash
cd /mnt/c/isaacsim/EC545/simulation/mission
RUST_LOG=off python3 clear_lane_v2.py --dry
```
2. Then the full mission: `RUST_LOG=off python3 clear_lane_v2.py` (or `_v1.py`, or `_v0.py` for the step version) (Ctrl+C stops the wheels).

## Mission pieces → EC545 FSM

The EC545 FSM and owners are decided at the team meeting on Fri 2026-11-20. The current mission already splits into these pieces, which can become FSM states:

| Piece (file) | Role now | Likely EC545 area |
|---|---|---|
| `survey_lidar.py` | Lidar finds tables; arm camera checks them | Perception |
| `fast_grab.py`, `park_table.py` | Approach with obstacle check; table fit, odom helpers | Movement |
| `gaze.py` | Camera model + 4-joint gaze | Perception |
| `pick.py` | Pick / tray / place via `/kinematics/set_pose_target` + `/servo_controller` | Manipulation (EC601 side) |
| `landerpi_mission.py` | Runs the pieces in order | Task scheduling |

## Known issues

- Isaac Sim runs at about 20 % of real time on CJ's laptop. The scripts use sim time, so they still work.
- The cube slides about 2 cm on the tray while driving, and can slip out when picked back up.
- Not checked on the real robot: the odometry topic used by `survey_lidar.py` (`ODOM_TOPIC`) and the `/scan_raw` angle convention.
- `ros2_bridge/landerpi_sim.launch.py`'s comment shows an old folder path (`/mnt/c/isaacsim/ManiMo/code/SP3`). Use the path in step 4 above.
- **Arena:** the lane and target box are built from CJ's tape measurements (2026-11-19); tape widths, start distance and the green line are still "choice" values. Floor size, walls and real debris objects are not modelled.
- **v3 corridor mode:** stops ~0.7 m past the debris band, and clears cubes it could drive around (see the v3 open points above).
- **Real robot odometry is commanded, not measured:** Hiwonder's `odom_publisher_node.py` integrates the *commanded* `cmd_vel` into `odom_raw` (no wheel encoders); `/odom` is an EKF of that + lidar odometry (`odom_rf2o`) + IMU. If the wheels stall, `/odom` still moves (seen 2026-11-20: 0.27 m of odometry, robot didn't move). v4's still looks measure the cube with the camera, which catches this.
- **Real robot purple target:** not detected yet; needs a real frame with the purple tape in view to set the colour range.

## For AI agents helping a teammate

- Don't invent paths, topics or results. Check them with `ros2 topic list --no-daemon`, `ls`, or the files here.
- Don't push to `main`. Work on a branch and open a PR.
- Never paste passwords or tokens.
- Real-robot commands are a separate matter: never move the real robot's wheels unless CJ says so.

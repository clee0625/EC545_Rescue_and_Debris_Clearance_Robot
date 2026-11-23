# EC545 Rescue and Debris Clearance Robot

Final project repository for EC545 (Boston University).
A mobile manipulator that clears debris for rescue work, built on the **Hiwonder LanderPi**: mecanum base, 5-joint arm with gripper, MS200 2-D lidar, Aurora930 depth camera and IMU, running ROS 2.
EC545 focuses on **movement, task scheduling and perception**. The same LanderPi is used in an EC601 project (ManiMo) that focuses on grasping with reinforcement learning.

> **Private repo.** `simulation/isaacsim/robots/` and `simulation/hiwonder_msgs_src/` are derived from Hiwonder's LanderPi files (license not checked). Don't copy them into a public repo.

## Team

| Member | Area |
|---|---|
| Cheongjae Lee (CJ) | Simulation (Isaac Sim + ROS 2) |
| Seunghyun Sun (SY) | Hardware Testing               |
| Mingjin Lu (MJ)    | Hardware Testing               |
| Anshu Behera       | FSM Draft Up                   |

## Where everything is

```
EC545_Rescue_and_Debris_Clearance_Robot/
├── README.md                ← this file: project overview and map
├── InstallationGuide.md     ← first-time laptop setup: Isaac Sim, WSL, ROS 2 Jazzy, Zenoh, LanderPi import
├── simulation/              ← LanderPi in Isaac Sim, with the same ROS 2 interfaces as the real robot
│   ├── README.md            ← how to run it (laptop and BU SCC), topics, mission → FSM map, known issues
│   ├── isaacsim/            ← LanderPi.usd scene + robots/ payloads it loads (keep together)
│   ├── ros2_bridge/         ← sim-side ROS 2 nodes (launch file, bridge, lidar filters, IK service)
│   ├── mission/             ← sim mission: find → approach → pick → tray → drive → place
│   ├── scene_setup/         ← Isaac Sim Script Editor scripts: graphs, sensors, gripper fix, random tables + cube
│   ├── tools/               ← arm pose, drive test, drive diagnostics, true cube pose
│   ├── hiwonder_msgs_src/   ← Hiwonder message packages to build in WSL
│   └── docs/                ← SETUP_laptop.md, SCC_IsaacSim_GUI_HANDOFF.md (Isaac Sim GUI on BU SCC)
└── real_demo/               ← the real LanderPi
    ├── README.md            ← start-up, beep, hotspot, SSH, container, copying code, the step-by-step pick, shutdown
    ├── robot_home/          ← scripts that go into the robot's container (/home/ubuntu)
    │   ├── jog.py, servo_check.py         ← arm jogging, taught poses, gripper; one-servo tests
    │   └── perception/                    ← camera estimate, approach + pick, perception service, RL policy node
    ├── poses_2026-11-16.json ← taught "above" / "grasp" poses (reference)
    ├── sample_frames/       ← real camera frames for offline tests
    └── docs/                ← real camera measurements (accuracy, rate, blind zone)
```

| Start here if you want to… | Go to |
|---|---|
| set up your own laptop | `InstallationGuide.md` |
| run the simulation on a laptop | `simulation/README.md`, section "A. Laptop" |
| open Isaac Sim on BU SCC instead (no NVIDIA RTX laptop) | `simulation/docs/SCC_IsaacSim_GUI_HANDOFF.md` |
| work on movement, perception or task scheduling in sim | `simulation/mission/` |
| start and connect to the real robot | `real_demo/README.md`, sections 1–2 |
| run the real step-by-step cube pick | `real_demo/README.md`, section 5 (`jog.py`) |
| use the camera on the real robot | `real_demo/README.md`, section 6, and `real_demo/docs/` |

Same content in two places (kept for now): `InstallationGuide.md` = `simulation/docs/SETUP_laptop.md`. If you change one, change both, or the team can keep only one.

## Quick start

**Simulation**

1. Set up a laptop with `InstallationGuide.md` (or the SCC with `simulation/docs/SCC_IsaacSim_GUI_HANDOFF.md`).
2. Clone this repo to `C:\isaacsim\EC545` (WSL: `/mnt/c/isaacsim/EC545`). The run steps assume this path.
3. Follow **"A. Laptop"** in `simulation/README.md`: Zenoh router → Isaac Sim (open `LanderPi.usd`, Play) → `ros2 launch ./landerpi_sim.launch.py` → run a mission or tool.

**Real robot**

1. Power on, wait for the arm to move and the beep.
2. Join the robot's `HW-` hotspot → `ssh pi@192.168.149.1` → `docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh`.
3. Follow `real_demo/README.md` from section 2 (battery check) onward.

## Status (2026-11-20)

| Part | State |
|---|---|
| LanderPi in Isaac Sim + ROS 2 bridge (laptop) | Works on the test laptop (sim TF from `robot_state_publisher`, arm starts in the real boot pose) |
| Arena scene (`simulation/scene_setup/build_arena.py`) | RASTIC lane + target box from tape measurements of the arena, random shift/turn; no-tape debris-band mode for v3 |
| Lane detection (`lane_detect.py`) | Works in sim; 19/19 synthetic cases. Real robot (2026-11-20): lane found at the start (width read 0.34 m); **purple target not detected** (colour range only tuned in sim); 0.9–1.8 s per frame on the Pi at full resolution |
| Clear-the-lane mission v0 / v1 / v2 (lane tape) | Works in sim: 3/3 cubes cleared, parks in the target box (v1 63.5 s sim vs v0 103 s) |
| **v4 (real-robot version of v2)** | **Real robot 2026-11-20: 3/3 cubes cleared, `DONE` in ~2 min at `--speed 0.75` (videos).** Not run in sim. Target off (stops after `--cubes 3`). See `simulation/README.md`, v4 |
| **v5 (v4 + fixes from the 2026-11-22 real runs)** | **Real robot 2026-11-22: 3/3 cubes cleared and parked in the target box in 1 min 39 s (`--park`, `--speed 0.75`).** Not run in sim. Details, findings and open items: `real_demo/RESULTS_2026-11-22.md` |
| **v5b (v5 + lane-memory fix + all-yellow floor)** | **Real robot 2026-11-22 22:53: 3/3 cubes cleared and parked on the yellow lane, body stayed inside the lines (one run).** Run with `LANE_COLOR=yellow`. Details: `real_demo/RESULTS_2026-11-22.md` |
| v6 (v5 + faster vision setting, approach uses the camera while driving) | Real robot 2026-11-22 22:21, one run: 3/3 cubes and parked, but no time saved (the vision stops delivering frames late in each approach; cause not known). Details: `real_demo/RESULTS_2026-11-22.md`, evening session |
| v3 (no tape: survey, cheapest route, cross a debris band) | Runs in sim (2026-11-19): survey maps 63/64 cubes, picks the cheapest route (checked against the truth file), clears it. Open: stops ~0.7 m past the band; clears cubes it could drive around |
| FSM write-up | v2 in `simulation/mission/FSM.md`; states and owners to decide Fri 2026-11-20 |
| Isaac Sim GUI on BU SCC | Works through BU RCS's `run_vulkan.sh` (`simulation/docs/SCC_IsaacSim_GUI_HANDOFF.md`); ROS 2 scripts in `simulation/scc/`; a full mission run on the SCC not confirmed |
| Earlier table mission (find, pick, tray, drive, place) | Works in sim; cube can slip on the tray |
| Real robot: start-up, connect, step-by-step pick with `jog.py` | Done on 2026-11-16 (pick taught by jogging) |
| Real robot: camera estimate | Done on 2026-11-17 |
| Real robot: hardware test of v0 / v2 (`real_demo/HARDWARE_TEST_v0_v2.md`) | Run 2026-11-20: Phase 1 interfaces pass; Phase 3 arm side poses pass; Phase 4 wheel tests skipped. v0 cleared the cubes but didn't stop at the target (purple not seen). v2 at full speed hit the blue cube and missed the green one (vision ~1–2 s behind) → v4 |
| Real robot: drive to cube + pick (`approach_pick.py`) | Not run (wheel tests first) |

## Working in this repo

- Work on a branch (`<initials>/<topic>`, e.g. `cj/simulation`) and open a pull request into `main`.
- Never commit passwords, tokens or keys.
- Real robot: test drive commands with the robot on a stand first, then on the floor with clear space.

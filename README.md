# EC545 Rescue and Debris Clearance Robot

Final project repository for EC545 (Boston University).
A mobile manipulator that clears debris for rescue work, built on the **Hiwonder LanderPi**: mecanum base, 5-joint arm with gripper, MS200 2-D lidar, Aurora930 depth camera and IMU, running ROS 2.
EC545 focuses on **movement, task scheduling and perception**. The same LanderPi is used in an EC601 project (ManiMo) that focuses on grasping with reinforcement learning.

> **Private repo.** `simulation/isaacsim/robots/` and `simulation/hiwonder_msgs_src/` are derived from Hiwonder's LanderPi files (license not checked). Don't copy them into a public repo.

## Team

| Member | Area |
|---|---|
| Cheongjae Lee (CJ) | Simulation (Isaac Sim + ROS 2), hardware testing |
| Seunghyun Sun (SY) | TBD (team meeting Fri 2026-11-20) |
| Mingjin | TBD |
| Anshu | TBD |

The task flow is planned as a finite-state machine (FSM) with one owner per state. Owners are decided Fri 2026-11-20.

## Where everything is

```
EC545_Rescue_and_Debris_Clearance_Robot/
├── README.md                      ← this file
├── InstallationGuide.md           ← first-time laptop setup: Isaac Sim, WSL, ROS 2 Jazzy, Zenoh, LanderPi import
├── isaacsim/
│   ├── SCC_IsaacSim_GUI_HANDOFF.md← Isaac Sim GUI on BU SCC (for laptops without an NVIDIA RTX GPU)
│   └── dummy.md                   ← placeholder
└── simulation/                    ← LanderPi in Isaac Sim with the real robot's ROS 2 interfaces
    ├── README.md                  ← how to run it (laptop and SCC), topics, known issues
    ├── isaacsim/                  ← LanderPi.usd scene + robots/ payloads it loads (keep together)
    ├── ros2_bridge/               ← sim-side ROS 2 nodes (launch file, bridge, lidar filters, IK service)
    ├── mission/                   ← current mission: find → approach → pick → tray → drive → place
    ├── scene_setup/               ← Isaac Sim Script Editor scripts: graphs, sensors, gripper fix, random tables + cube
    ├── tools/                     ← arm pose, drive test, drive diagnostics, true cube pose
    ├── hiwonder_msgs_src/         ← Hiwonder message packages to build in WSL
    └── docs/                      ← SETUP_laptop.md, SCC_IsaacSim_GUI_HANDOFF.md
```

| Path | What it is | Start here if you want to… |
|---|---|---|
| `InstallationGuide.md` | Step-by-step setup for a Windows laptop with nothing installed (written for Isaac Sim 6.1; 6.2 at `C:\isaacsim-6.2` also works) | set up your own laptop |
| `isaacsim/SCC_IsaacSim_GUI_HANDOFF.md` | Running the Isaac Sim GUI on BU SCC OnDemand Desktop; written for teammates' AI agents too | use the SCC instead of a laptop |
| `simulation/README.md` | Daily start-up (Zenoh router, Isaac Sim, bridge, mission), ROS 2 topic table, mission-to-FSM map | run the simulation |
| `simulation/isaacsim/LanderPi.usd` | Scene: LanderPi with camera, lidar and IMU | open the robot in Isaac Sim |
| `simulation/ros2_bridge/` | `landerpi_sim.launch.py` starts everything WSL needs next to Isaac Sim | connect ROS 2 to the sim |
| `simulation/mission/` | `landerpi_mission.py` plus its pieces (`survey_lidar`, `fast_grab`, `gaze`, `pick`, `park_table`) | work on movement, perception or task scheduling |
| `simulation/scene_setup/` | Run inside Isaac Sim's Script Editor | change or rebuild the scene |
| `simulation/tools/` | Small tests (`arm_pose.py home`, drive test) | check the robot moves |

Duplicates (same content, kept for now): `InstallationGuide.md` = `simulation/docs/SETUP_laptop.md`, and `isaacsim/SCC_IsaacSim_GUI_HANDOFF.md` = `simulation/docs/SCC_IsaacSim_GUI_HANDOFF.md`. Edit both if you change one, or the team can pick one location.

## Quick start (simulation)

1. Set up a laptop with `InstallationGuide.md` (or the SCC with `isaacsim/SCC_IsaacSim_GUI_HANDOFF.md`).
2. Clone this repo to `C:\isaacsim\EC545` (WSL: `/mnt/c/isaacsim/EC545`). The run steps assume this path.
3. Follow **"A. Laptop"** in `simulation/README.md`: Zenoh router → Isaac Sim (open `LanderPi.usd`, Play) → `ros2 launch ./landerpi_sim.launch.py` → run a mission or tool.

## Status (2026-11-18)

| Part | State |
|---|---|
| LanderPi in Isaac Sim + ROS 2 bridge (laptop) | Works on the test laptop |
| Mission (find, pick, tray, drive, place) | Works in sim; cube can slip on the tray |
| Isaac Sim GUI on BU SCC | Works through BU RCS's `run_vulkan.sh` (`simulation/docs/SCC_IsaacSim_GUI_HANDOFF.md`); ROS 2 scripts in `simulation/scc/`; a full mission run on the SCC not confirmed |
| Arena (RASTIC) scene | Not built: needs floor size, wall height, obstacle/debris layout |
| FSM states and owners | To decide Fri 2026-11-20 |
| Real-robot code | Not in this repo yet |

## Working in this repo

- Work on a branch (`<initials>/<topic>`, e.g. `cj/simulation`) and open a pull request into `main`.
- Never commit passwords, tokens or keys.
- Real robot: test drive commands with the robot on a stand first, then on the floor with clear space.

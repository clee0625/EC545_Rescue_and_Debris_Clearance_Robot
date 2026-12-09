# Isaac Sim GUI and ROS 2 on BU SCC

How to open the Isaac Sim 6.2 GUI on a BU SCC OnDemand Desktop through BU RCS's `run_vulkan.sh` wrapper, and run the LanderPi scene with ROS 2.
Short version of the same steps: `simulation/scc/README_SCC.md`.

Placeholders used below:

| Placeholder | Replace with |
|---|---|
| `<PROJ>` | your SCC project folder, e.g. `/projectnb/<your project>/<your folder>` |
| `<SCC project>` | your SCC project name (the one you pick in OnDemand) |

## 1. Why the extra steps

- SCC GPUs default to `Exclusive_Process` compute mode. Vulkan then can't create a device (`vkCreateDevice failed`), so the GUI fails while headless CUDA training works. Fix: ask for Default compute mode when the desktop starts (section 3, step 1).
- `run_vulkan.sh` (BU RCS) shows the container only the GPU the job was given, so Vulkan renders on the right GPU.
- `run_vulkan.sh` must be called with `--nolocal`. Without it, the SCC's `/usr/local` hides the container's `/usr/local/lib/libcarb.env.shim.so` and Isaac Sim doesn't start.
- `run_vulkan.sh` starts the container with `--contain`, which gives it a private `/dev/shm`. ROS 2 (Fast DDS) then puts its data where the ROS 2 container can't see it: topics are listed, but no messages arrive. `simulation/scc/isaacsim_ros.sh` shares the node's `/dev/shm`, and both sides use Fast DDS over UDP only (`simulation/scc/fastdds.xml`).

## 2. One-time setup

1. Get `run_vulkan.sh` from BU RCS (help@scc.bu.edu) and put it in `<PROJ>/vulkan_test/`.
2. Isaac Lab container (Isaac Sim 6.2 inside), `nvcr.io/nvidia/isaac-lab:3.0.0`, saved as `<PROJ>/containers/isaaclab.sif`.
3. ROS 2 Jazzy container:
   ```bash
   cd <PROJ>/containers
   singularity pull ros_jazzy.sif docker://ros:jazzy-ros-base
   ```
4. Clone this repo into `<PROJ>/EC545`.
5. Build the Hiwonder message packages (`simulation/hiwonder_msgs_src/*`) with `colcon build` inside the ROS 2 container, into `<PROJ>/ros_ws`:
   ```bash
   mkdir -p <PROJ>/ros_ws/src
   cp -r <PROJ>/EC545/simulation/hiwonder_msgs_src/* <PROJ>/ros_ws/src/
   singularity exec -B <PROJ> <PROJ>/containers/ros_jazzy.sif bash -c "source /opt/ros/jazzy/setup.bash && cd <PROJ>/ros_ws && colcon build"
   ```
6. GUI launcher `<PROJ>/scripts/isaacsim_gui_vulkan.sh`: runs a command in the Isaac Lab container through `run_vulkan.sh --nolocal exec`, with writable cache folders mounted for Isaac Sim (kit, ov, pip, GL and compute caches, warp) and `ACCEPT_EULA=Y PRIVACY_CONSENT=Y` set. `ACCEPT_EULA=Y` accepts NVIDIA's EULA; read it first. The scripts in `simulation/scc/` call this launcher.

## 3. Each session

1. Open https://scc-ondemand.bu.edu → **Interactive Apps → Desktop**. Pick `<SCC project>` and **1 GPU**. In **Extra qsub arguments**, enter exactly:
   ```
   -v COMPUTE_MODE=Default
   ```
   Launch, then open a terminal **inside the desktop** (the OnDemand web shell is outside the desktop job, so GPU commands don't work there).
2. Check the GPU. Your GPU's row should say `Default`. If it says `Exclusive_Process`, the qsub argument didn't apply: start a new desktop.
   ```bash
   nvidia-smi --query-gpu=index,name,compute_mode --format=csv
   ```
3. In every terminal you open, set the project folder and go to the repo:
   ```bash
   export PROJ=<PROJ>
   cd $PROJ/EC545
   ```
4. Terminal 1, Isaac Sim with its ROS 2 bridge on:
   ```bash
   simulation/scc/isaacsim_ros.sh
   ```
   The first start can take several minutes (shader compile); wait for `app ready`. Then **File → Open** `simulation/isaacsim/LanderPi_rescue.usd` and press **Play**.
   For the GUI alone (no ROS 2): `$PROJ/scripts/isaacsim_gui_vulkan.sh /isaac-sim/isaac-sim.sh`
5. Terminal 2, the bridge (restart it after every Stop → Play in Isaac Sim):
   ```bash
   simulation/scc/ros_run.sh ros2 launch simulation/ros2_bridge/landerpi_sim_scc.launch.py
   ```
6. Terminal 3, check the topics. You should see `/clock`, `/odom`, `/ascamera/...` and `/kinematics/...`:
   ```bash
   simulation/scc/ros_run.sh ros2 topic list
   ```
   Then run the mission:
   ```bash
   simulation/scc/ros_run.sh env LANE_COLOR=yellow python3 simulation/mission/clear_lane_v11.py --cubes 2
   ```

ROS 2 settings (domain 77, Fast DDS over UDP only) are in `simulation/scc/ros_env.sh`. Isaac Sim and the ROS 2 container must use the same values.

## 4. Messages

Harmless (ignore them):

- Repeated OmniHub warnings while Isaac Sim starts.
- `WARNING: While bind mounting '/scratch:/scratch': destination is already in the mount point list`
- `[Warning] [usd.schema.isaac.robot_schema.utils] Robot at ... has joints missing from schema relationship` (when the LanderPi loads)

Real failures (stop and collect the output):

- `vkCreateDevice failed`, `No device could be created`, `ERROR_INITIALIZATION_FAILED`
- No window, or a black window, with GLX/X11 errors
- `ros2 topic list` shows the topics but `ros2 topic echo` prints nothing: check that both sides use `simulation/scc/ros_env.sh` and that `/dev/shm` is shared (section 1)

In the GUI:

- If the view looks grainy, set the renderer to **Minimal** and raise the resolution.
- Use the OnDemand Desktop for anything that renders. Plain `qsub` batch jobs that only train (no rendering) work without it.

## 5. If it still fails

Collect: the node name (`hostname`), the `nvidia-smi` line from section 3 step 2, the first error lines of the Isaac Sim log, and the command you ran. Send them to BU RCS at help@scc.bu.edu.

## 6. Status (2026-12-09)

| Item | Status |
|---|---|
| Isaac Sim GUI through `run_vulkan.sh` | Opened (`app ready`) on an OnDemand desktop, 2026-12-07 |
| ROS 2 between Isaac Sim and the ROS 2 container | Topics listed; data flow being fixed with the shared `/dev/shm` + UDP-only Fast DDS settings |
| Full mission run on the SCC | Not confirmed |
| Rendering in plain `qsub` batch jobs | Not tested with this method |

---
Sources: BU RCS support (Default compute mode, `run_vulkan.sh`); BU RCS "Using the SCC" tutorial; Isaac Sim requirements, https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html

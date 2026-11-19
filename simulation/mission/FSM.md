# EC545 clear-the-lane mission: FSM states (v2)

For Anshu's FSM draft. It describes what `clear_lane_v2.py` does today in Isaac Sim, state by state, so the team FSM can map onto working code. Written 2026-11-19 by CJ.
Values are the v2 settings in the code; "(choice)" means set by us, not measured. v0 (`clear_lane_v0.py`, stop-and-look) and v1 (`clear_lane_v1.py`) use the same states, but run them in steps.

## The task

Three 30 mm cubes lie inside a 1.95 m lane of blue tape (39–41 cm wide). The robot must:

- move each cube to just outside the nearer lane line,
- never let its own body leave the lane,
- stop in the target box at the end (purple crossing line, 40 cm box).

## State diagram

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> LOOK
    LOOK --> CRUISE: lane seen, no cube within 0.45 m, purple line not within 0.8 m
    LOOK --> APPROACH: cube in the lane within 0.45 m
    LOOK --> PARK: purple line within 0.8 m and no cube in the lane
    LOOK --> ABORT: no frame / TF, lane never seen, travelled > 4 m
    CRUISE --> APPROACH: cube in the lane within 0.45 m (no stop)
    CRUISE --> LOOK: purple line within 0.8 m, or lane lost
    CRUISE --> ABORT: travelled > 4 m
    APPROACH --> PICK: base within 1 cm of the pick spot
    PICK --> CARRY: cube closed in the gripper (lift starts, no wait)
    PICK --> ABORT: no IK for the grasp
    CARRY --> PLACE: base within 1.5 cm of the lane-edge spot
    PLACE --> CRUISE: cube down, jaws lifted clear, arm going home (no stop)
    PLACE --> ABORT: no IK for the place
    PARK --> DONE
    DONE --> [*]
    ABORT --> [*]
```

In the code, CARRY and PLACE share the log tag `PLACE`. Every transition is printed and written to `clear_lane_v2_<time>.csv`.

## Who moves what

| State | Wheels | Arm | Camera / vision |
|---|---|---|---|
| INIT | stopped | → boot pose 500/730/130/100/500, gripper open | – |
| LOOK | stopped (0.4 s settle) | boot pose | one still frame: lane + cubes + target |
| CRUISE | continuous, 20 commands/s | boot pose | every frame, background thread |
| APPROACH | continuous to the pick spot | aims the camera at the cube every 0.25 s; pre-grasp in the last 8 cm | every frame: cube re-measured |
| PICK | stopped | wrist turn → down → close → lift (lift runs into CARRY) | – |
| CARRY | continuous to the lane edge | aims the camera at the drop spot; place pose in the last 12 cm | every frame: side line + other cubes |
| PLACE | stopped | down → open → straight up 5 cm → home (home runs into CRUISE) | – |
| PARK | go-to-pose | boot pose | – |

## States in detail

### INIT
- **Does:** waits for odometry, camera info and the sim clock (15 s at most), then moves the arm to the boot pose with the gripper open.
- **Exit:** → LOOK. If inputs are missing, the program ends with a message.

### LOOK (stop and look)
- **Does:** stops the wheels, waits `SETTLE` (0.4 s), and takes one fresh RGB + depth frame. It runs:
  - `lane_detect.detect_lane`: blue lane lines, purple target line, start line;
  - `estimate.estimate`: red, green and blue cubes.
  Each cube is marked IN or out of the lane. Cubes already outside are remembered, so drop spots avoid them.
- **Outputs:** lane offset, heading and width; cube positions; `target_x` (distance to the purple line). The lane is stored in odometry (`remember_lane`) for the body-in-lane limit.
- **Exit:**
  - nearest IN cube ≤ 0.45 m → APPROACH;
  - IN cube farther away, or no cube → CRUISE;
  - no IN cube and purple line < 0.8 m → PARK;
  - ABORT on no frame or TF, lane never seen with both lines, or more than 4 m travelled.
- **Code:** main loop, `Mission.look()`.

### CRUISE (continuous lane following)
- **Does:** drives down the lane, steering from the newest processed frame. The vision runs in a background thread; the wheels get a command 20 times a second.
  - **Forward speed:** 0.28 m/s with no cube. Heading for a cube, it slows over the last 0.20 m but never goes below 0.12 m/s.
  - **Sideways:** 2.0 × lateral error, at most 0.15 m/s, toward the lane centre, or toward the cube's side as far as the body may go.
  - **Turning:** 1.5 × heading error, at most 0.5 rad/s, keeping the robot parallel to the lane.
  - **No fresh lane frame** (for example while the arm is still swinging home): it steers from the lane remembered in odometry at 0.15 m/s, for up to 0.40 m.
- **Exit:**
  - IN cube ≤ 0.45 m → APPROACH, directly, without stopping;
  - purple line < 0.8 m with no IN cube → LOOK, then PARK;
  - lane lost (no good frame for 2 s, and past the 0.40 m memory) → LOOK;
  - more than 4 m → ABORT;
  - 60 s → LOOK.
- **Code:** `cruise()`.

### APPROACH (base and arm together)
- **Does:**
  - The base drives so the cube ends **16.5 cm straight ahead** (the grasp spot, as taught on the real robot): K_POS 2.5, 0.08–0.25 m/s, stopping within 1 cm.
  - The arm re-aims the camera at the cube every 0.25 s (`gaze.py`).
  - Every frame re-measures the cube's position and its side direction, using the robot pose at the time the frame was taken.
  - 8 cm from the spot, the arm leaves the camera aim and goes to pre-grasp, 4 cm above the cube, while the base finishes.
- **Exit:** base within 1 cm → PICK. Safety limit: 90 s.
- **Code:** `track_pick()`, first half.

### PICK
- **Does:**
  1. Small pre-grasp correction.
  2. **Wrist turn:** reads the jaws' closing direction from TF and turns servo 5 by at most ±45°, so the jaws close on two opposite faces, not the corners.
  3. Down (0.6 s), close (gripper 500, 0.7 s).
  4. Starts the lift (0.6 s) **without waiting**.
- **Exit:** → CARRY while the lift is still running. No IK → ABORT.
- **Code:** `track_pick()`, second half, and `wrist_for_faces()`.

### CARRY (to the nearer lane edge)
- **Does:**
  - Picks the lane line **nearer to the robot** at that moment.
  - The base shifts sideways toward it, but only until its body (half-width 8.7 cm) is 1 cm inside the tape. The robot centre stays within about ±8.7 cm of the lane centre.
  - The camera watches the drop spot: 4.5 cm beyond the line, beside the turntable.
  - Each frame re-measures that line and moves the spot along the lane if another cube is already there (7 cm clearance).
  - 12 cm before the edge, the arm moves to the place pose.
- **Exit:** base within 1.5 cm of the edge spot → PLACE.
- **Code:** `carry_place()`, first half.

### PLACE
- **Does:**
  1. Waits until the arm has finished moving to the place pose.
  2. Straight down (0.45 s), opens (0.35 s).
  3. **Jaws straight up 5 cm** (0.35 s), clearing the cube's top by about 2.7 cm. This step exists because the arm once hit the placed cube on its way home.
  4. Sends the arm home without waiting.
  - If the arm can't reach 4.5 cm beyond the line, it tries 3.5 cm, then 3.0 cm.
- **Exit:** → CRUISE, without stopping (the arm finishes going home meanwhile). No IK at any distance → ABORT, still holding the cube.
- **Code:** `carry_place()`, second half, and `handle_cube()`.

### PARK
- **Does:** drives to 0.20 m past the purple line, the middle of the 40 cm target box, on the lane centre.
- **Exit:** → DONE.

### DONE / ABORT
- The wheels get zero-speed commands, and the log path is printed. Ctrl+C also goes through ABORT and stops the wheels.

## Rules that hold in every state

- **The body never leaves the lane:** every drive goal is clamped so the footprint stays inside the lane lines, parallel to the lane (`clamp()`).
- **Lane = blue tape only:** fitted from camera floor pixels. Cubes are checked against the lane; they don't define it. Green tape is ignored.
- **The real robot is refused** unless `--real` is given and YES is typed. The wheels move, so only use it when CJ says, after the wheel tests.

## How it runs in the simulation

```
Windows: Isaac Sim 6.2 ── LanderPi.usd + arena (build_arena.py)
            │  ROS 2 bridge (Zenoh): /joint_states, camera rgb + depth, /odom, /clock, /scan
WSL terminal 1: Zenoh router
WSL terminal 2: landerpi_sim.launch.py
            ├─ landerpi_sim_bridge.py    /controller/cmd_vel, /servo_controller -> sim joints
            ├─ sim_kinematics_node.py    /kinematics/set_pose_target (arm IK, as on the robot)
            ├─ lidar filters             /scan
            ├─ robot_state_publisher     /tf from /joint_states + URDF
            └─ static TF                 depth_cam_link -> depth_camera_link
WSL terminal 3: clear_lane_v2.py
            ├─ ROS thread                 subscriptions (camera, odom, joint states, TF)
            ├─ vision thread              newest frame -> lane_detect + estimate
            └─ main thread                the FSM: 20 Hz wheel commands, arm commands, IK calls
```

- **Same interfaces as the real robot:** `/controller/cmd_vel`, `/servo_controller`, `/kinematics/set_pose_target`, and the camera topics `/ascamera/camera_publisher/...`. The same mission can drive the real LanderPi, but only after the wheel tests.
- **Sim time:** the mission uses the sim clock, so it works even though Isaac Sim runs at roughly 20% of real time on CJ's laptop. Times in the log are sim seconds.
- **Results so far (sim, 3 cubes):**
  - v0: 103 s;
  - v1: 63.5 s;
  - v2: 3/3 cleared and parked. An updated v2 run is pending: after its first run, v2 got the vertical lift, memory steering and arm-pose waits.
- **To run it:** see `simulation/README.md`. In short: start the router, start Isaac Sim and Play, run `ros2 launch ./landerpi_sim.launch.py`, check TF, then `python3 clear_lane_v2.py`.

## Suggested mapping to the EC545 areas

| EC545 area | States / code |
|---|---|
| Perception | LOOK and the vision thread: `lane_detect.py`, `estimate.py` |
| Movement | CRUISE, APPROACH (base), CARRY (base), PARK; lane clamp |
| Manipulation | APPROACH (arm aim), PICK, PLACE: `pick.py`, `gaze.py` |
| Task scheduling | The main loop: which state is next, the cube order (nearest IN cube first), drop side (nearer line), ABORT rules |

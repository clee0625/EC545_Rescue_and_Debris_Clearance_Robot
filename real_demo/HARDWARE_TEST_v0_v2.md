# Hardware test: clear-the-lane mission on the real LanderPi (v0, then v2)

For Mingjin and SY. Written by CJ, 2026-11-19.
Goal: run the mission that works in Isaac Sim (`simulation/mission/clear_lane_v0.py`, then `clear_lane_v2.py`) on the real robot in the RASTIC lane, one phase at a time.
**Don't skip a phase.** Each one has a pass check; stop at the first fail and send the report (section 8).

## 0. Rules (every session)

- **One person at the power switch** whenever anything moves.
- **Wheels:** allowed only after Phase 4 (wheel tests) passes in this session. Until then the robot is **on its stand, wheels off the ground**.
- **Gripper between 200 and 700.** With `--real` the mission uses open 201 / close 400 (the values that held the cube on 2026-11-16; 150 pushes on the open stop, 420+ heats the servo).
- **Never** request voltage or torque state from the bus-servo service (`get_voltage`, `get_torque_state`): it crashed the driver.
- **Ctrl+C stops the mission and the wheels.** If it doesn't, use the switch.
- **Battery:** check it at the start and after every run (`real_demo/README.md`, section 2). Charge when it beeps several times or the reading drops a lot from the start.
- Start-up, hotspot, SSH and the container are in `real_demo/README.md`, sections 1–2. This guide assumes you can get into the `MentorPi` container.

## 1. Set up the lane

**Where:** RASTIC arena (the lane in CJ's photos: 1.95 m of blue tape, 39–41 cm wide, purple/blue target box at the end)

**Steps:**

1. Place the three kit cubes (red, green, blue, 30 mm) inside the lane, staggered: about 0.5, 1.0 and 1.5 m from the start line, a few cm left or right of the centre, any rotation.
2. Mark the robot's start spot: centred on the lane, about 30 cm behind the blue start line, facing down the lane.
3. Clear the area around the lane. Cubes will be put just outside the lane lines.

## 2. Copy the code onto the robot

The mission needs this folder layout: `simulation/mission/` next to `real_demo/robot_home/` (with `perception/` inside it).

**Where:** laptop WSL (steps 1–2), then the Pi (step 3)

**Steps:**

1. Pack the two folders from the repo:
```bash
cd /mnt/c/isaacsim/EC545
git pull
tar czf /tmp/ec545_robot.tgz simulation/mission real_demo/robot_home
scp /tmp/ec545_robot.tgz pi@192.168.149.1:~/
```
2. SSH into the Pi:
```bash
ssh pi@192.168.149.1
```
3. Copy into the container and unpack:
```bash
docker cp ~/ec545_robot.tgz MentorPi:/home/ubuntu/
docker exec -it -u ubuntu -w /home/ubuntu MentorPi bash -c "mkdir -p ec545 && tar xzf ec545_robot.tgz -C ec545 && ls ec545/simulation/mission"
```
   Pass: the list shows `clear_lane_v0.py`, `clear_lane_v2.py`, `pick.py`, `gaze.py`, `survey_lidar.py`, `park_table.py`.

## 3. Phase 1 – interfaces (robot on its stand, nothing moves)

**Where:** inside the container: `docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh`

**Steps:**

1. Check the topics and the IK service the mission uses:
```bash
ros2 topic list | grep -E "cmd_vel|servo_controller|joint_states|^/odom$|ascamera"
ros2 service list | grep set_pose_target
```
   Pass: `/controller/cmd_vel`, `/servo_controller`, `/controller_manager/joint_states`, `/odom`, the camera topics, and `/kinematics/set_pose_target` are all there.
   `/kinematics/set_pose_target` missing (it was on 2026-11-20): start it in a second container shell with `ros2 launch kinematics kinematics_node.launch.py` and leave it running.
2. Check TF from the floor frame to the camera, and to the wrist (used for the wrist turn):
```bash
ros2 run tf2_ros tf2_echo base_footprint depth_camera_link
ros2 run tf2_ros tf2_echo base_link guide_rod_link
```
   Pass: each prints a transform (Ctrl+C after a few). The camera should be roughly 0.1 m ahead and 0.2–0.3 m above `base_footprint` at the boot pose.
3. Check the joint states are live:
```bash
ros2 topic hz /controller_manager/joint_states
```
4. Write down every missing item. **Missing = stop here** and send the report.

## 4. Phase 2 – perception only (nothing moves)

Put the robot (off its stand, wheels **not** commanded) at the start spot.

**Where:** container

**Steps:**

1. Lane at the start:
```bash
cd ~/ec545/real_demo/robot_home/perception
python3 lane_detect.py --save lane_frames
```
   Pass: `offset` within a few cm of how you placed the robot, `width` 0.37–0.43 m, the start line found about 0.3 m ahead. Note the `processing time` line.
2. Carry the robot by hand to about 1 m into the lane (pointing down the lane), and run it again. Then carry it to about 0.6 m before the purple line, and run it again.
   Pass: the lane is still found; near the end, `target (purple)` shows a distance. **If purple is "not seen" there, stop:** the purple colour range needs tuning on the saved frames.
3. Cubes: with a cube 25–40 cm ahead of the robot:
```bash
python3 estimate_once.py
```
   Pass: the cube's colour and position (forward error of a few mm, as measured on 2026-11-17).
4. Note the `processing time` values. **Above about 500 ms:** v2 will steer late at full speed. Use `--speed 0.5` or slower in Phase 6.

## 5. Phase 3 – arm only (robot on its stand, wheels never commanded)

Checks the poses the mission uses. The sideways place poses come from the sim log; they are **not previewed** on the real arm.

**Where:** container, `~/ec545/real_demo/robot_home`

**Steps:**

1. Relieve the gripper and go to the boot pose with `jog.py`. Type `grip 201`, then `go home`, then `q`:
```bash
cd ~/ec545/real_demo/robot_home
python3 jog.py
```
2. Try the right-side place pose from the sim (pulses), slowly, with a hand ready at the switch:
```bash
cat > pose_check.py <<'PY'
import time, rclpy
from servo_controller_msgs.msg import ServosPosition, ServoPosition
rclpy.init(); n = rclpy.create_node("pose_check")
pub = n.create_publisher(ServosPosition, "/servo_controller", 1); time.sleep(1.0)
def go(p, d):
    m = ServosPosition(); m.duration = float(d); m.position_unit = "pulse"
    m.position = [ServoPosition(id=i + 1, position=float(v)) for i, v in enumerate(p)]
    pub.publish(m); time.sleep(d + 0.5)
for pose in ([123, 217, 437, 136, 500], [500, 730, 130, 100, 500], [869, 208, 439, 138, 500], [500, 730, 130, 100, 500]):
    input("Enter = move to %s (Ctrl+C to stop) " % pose); go(pose, 3.0)
PY
python3 pose_check.py
```
   It visits: right-side place-above pose → boot → left-side place-above pose → boot, 3 s per move, asking before each.
   Pass: the arm swings out sideways with the gripper clear of the chassis and the wheels, and the turntable turns the expected way (123 = right, 869 = left). **Anything touches → switch off, stop, report.**

## 6. Phase 4 – wheel tests (stand first, then floor)

**Where:** container, `~/ec545/real_demo/robot_home/perception`

**Steps:**

1. **On the stand** (wheels in the air), 5 cm forward, then 5 cm left:
```bash
python3 approach_pick.py --wheel-test x
python3 approach_pick.py --wheel-test y
```
   Pass: the wheels turn and stop; the printed odometry changes in +x, then +y.
2. **On the floor,** same two commands, robot in open space.
   Pass: the robot moves about 5 cm forward, then about 5 cm left, and stops. These run at 0.05 m/s; if the motors jerk or stall at this speed, note it (v2 never goes below 0.08 m/s).
3. **Both pass → wheels are allowed for this session.** Any fail → no wheel phases today; send the report.

## 7. Phase 5 and 6 – the mission

Robot at the start spot, cubes in the lane (section 1), one person at the switch, one person filming.

### Phase 5: v0 (stop-and-look, 0.12 m/s)

**Where:** container

**Steps:**

1. Dry run first (one look, nothing moves):
```bash
cd ~/ec545/simulation/mission
python3 clear_lane_v0.py --real --dry
```
   Type `YES` when asked. Pass: `lane ok True`, width near 0.40, `next state would be …` makes sense.
2. Full run:
```bash
python3 clear_lane_v0.py --real
```
   Type `YES`. Watch for: the body crossing the tape, the arm hitting anything, the gripper squeezing too long. **Ctrl+C at once** if any happens.
3. Pass: all three cubes outside the lane, robot stops in the target box (`DONE`).

### Phase 6: v2 (continuous), slower first

Only after v0 passes.

**Steps:**

1. Half speed:
```bash
python3 clear_lane_v2.py --real --speed 0.5
```
2. If that passes, try `--speed 0.75`, then the full `python3 clear_lane_v2.py --real`.
3. Pass, same as v0. Also note: does it weave in the lane while cruising, does the wrist turn before grasping, does the arm lift straight up after placing.

## 8. Report back to CJ after each session

```
Date / who:
Battery start / end:
Phase reached:            1 / 2 / 3 / 4 / 5 / 6
First fail:               phase, step, what happened (one line)
Missing interfaces:       (Phase 1)
Lane detect:              width / offset / purple seen? / processing time (Phase 2)
Arm poses:                ok / touched what (Phase 3)
Wheel tests:              stand ok? floor ok? jerky at 0.05 m/s? (Phase 4)
Mission:                  v0 result, v2 result + speed, cubes cleared, time
Files:                    terminal output (copy-paste), CSV logs, saved lane frames, phone video
```

To get the logs and frames out (on the Pi, then the laptop):
```bash
docker cp MentorPi:/home/ubuntu/ec545/simulation/mission ~/mission_logs
docker cp MentorPi:/home/ubuntu/ec545/real_demo/robot_home/perception/lane_frames ~/lane_frames
```
```bash
scp -r pi@192.168.149.1:~/mission_logs pi@192.168.149.1:~/lane_frames /mnt/c/isaacsim/EC545_robot_logs/
```

## Known differences from the simulation (why each phase exists)

| Item | Sim | Real (to check) |
|---|---|---|
| Camera | ~steady frames | 6–9 Hz, stalls up to 0.75 s; blind closer than ~22 cm |
| Purple tape colour | tuned in sim | not checked on the real floor (Phase 2) |
| Vision processing time | ~0.1 s per frame on the laptop | Pi: unknown (Phase 2) |
| Sideways place reach (~16.5 cm beside the turntable) | works | not previewed on the real arm (Phase 3) |
| Gripper | open 150 / close 500 | open 201 / close 400 (`--real` sets these) |
| Wheels | rollers, odometry from sim | DC motors, odometry heading drift ~0.6°/min; low-speed behaviour unknown (Phase 4) |
| Joint states | measured by the sim | `/controller_manager/servo_states` is commanded, not measured |

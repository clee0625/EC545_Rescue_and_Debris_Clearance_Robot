# Real demo: running the LanderPi

How to start the real Hiwonder LanderPi, connect to it, put our code on it, and run the step-by-step cube pick.
Based on the real-robot sessions on 2026-11-16 and 2026-11-17. Anything not seen working on the robot is marked **NOT RUN**.

## Safety rules (read first)

- **Wheels:** for a drive test, put the robot on a stand first.
- One person stays at the power switch whenever the arm or wheels move.
- Gripper commands stay within **200–700**.
- Never request voltage or torque state from the bus-servo service (`get_voltage`, `get_torque_state`). It crashed the driver.
- Watch servo temperature. `jog.py` locks moves above 40 °C, or when a servo is more than 20 pulses from its command.

## What's here

```
real_demo/
├── README.md                ← this file
├── robot_home/              ← copy its contents to /home/ubuntu in the robot's MentorPi container
│   ├── jog.py               ← jog the arm in small steps, save / replay poses, set the gripper (never moves wheels)
│   ├── servo_check.py       ← test one servo at a time with read-back (jog.py imports it)
│   └── perception/
│       ├── estimate.py          ← object estimate from RGB + depth (colour, position, size, shape)
│       ├── estimate_all.py      ← same, but EVERY object of each colour (estimate.py keeps one per colour); used by clear_lane_v3
│       ├── estimate_once.py     ← grab one camera frame, run estimate.py, print + save the frame (listens only)
│       ├── approach_pick.py     ← drive up to the cube with the camera, then replay the taught pick (MOVES WHEELS)
│       ├── perception_node.py   ← ROS 2 "estimate now" service (Trigger + JSON)
│       ├── policy_node.py       ← runs the exported RL grasp policy; shadow mode (sends nothing) by default
│       ├── test_estimate.py     ← synthetic shape test for estimate.py (runs anywhere, no robot)
│       ├── lane_detect.py       ← EC545 lane: blue lane lines, purple target line, start line (listens only)
│       └── test_lane.py         ← synthetic lane test (runs anywhere, no robot)
├── HARDWARE_TEST_v0_v2.md  ← step-by-step real-robot test of the clear-the-lane mission (v0, then v2)
├── early_v0-v6/           ← missions v0–v6 + tools: everything that ran on the robot on 2026-11-20, one flat folder (copies; see early_v0-v6/README.md)
├── mission_v10-v12/       ← real-robot missions v10 r1–r15, v11 r7–r10, v12 r7–r18 (the rescue demo) + their helpers
├── HANDOFF_SY_2026-11-20.md ← status, v4, steps from SSH
├── RESULTS_2026-11-22.md   ← real runs of 2026-11-22: v5, run table, what the logs showed, open items
├── robot_logs/            ← logs and snapshots exported from the robot (2026-11-22_export: 216 MB, 2026-11-22_evening_export: 174 MB)
├── CLONE_REPO.md           ← how to get this private repo onto a laptop
├── poses_2026-11-16.json    ← the taught "above" / "grasp" poses, for reference (the live file is ~/poses.json on the robot)
├── sample_frames/           ← two real camera frames (npz + png) from 2026-11-17, for offline tests
└── docs/Real_camera_measurements_2026-11-16.md  ← measured camera accuracy, rate, blind zone
```

| Script | Moves | Status on the real robot |
|---|---|---|
| `jog.py` | arm + gripper (asks first) | Used 2026-11-16 to teach and run the pick |
| `servo_check.py` | one servo, ±10 pulses | Used 2026-11-16 (servo directions) |
| `estimate_once.py` | nothing | Used 2026-11-17 (camera estimate) |
| `perception_node.py` | nothing | NOT RUN on the robot |
| `approach_pick.py` | **wheels** + arm | **NOT RUN** (run the wheel tests first) |
| `policy_node.py` | arm only if `shadow:=false` | NOT RUN on the robot (needs onnxruntime + `policy.onnx` from SCC) |
| `estimate_all.py` | nothing | Sim only (clear_lane_v3 survey, 2026-11-19). NOT RUN on the robot |
| `lane_detect.py` | nothing | Run offline on the two saved real frames (2026-11-19): it finds the real floor tape (one blue, two green lines crossing ahead). NOT RUN live on the robot |

## 1. Start the robot

**Where:** at the robot (RASTIC arena)

**Steps:**

1. Put the robot on a table or stand, with the arm clear of anything around it.
2. Turn the power switch on.
3. Wait until the arm moves to its boot pose and the robot **beeps**. The ROS 2 nodes come up after that.
4. If the arm never moves or beeps, see Troubleshooting below (board USB).

Note: at boot the gripper is commanded to 150, but its open stop is about 201, so it keeps pushing against the stop. Relieve it with `grip 201` in `jog.py` (section 5).

## 2. Connect from your laptop

**Where:** laptop Wi-Fi, then a terminal (WSL or PowerShell)

**Steps:**

1. Join the robot's Wi-Fi hotspot. The name starts with `HW-`; the password is in the Hiwonder manual.
2. SSH into the robot's Raspberry Pi (the password is in the Hiwonder manual):
```bash
ssh pi@192.168.149.1
```
3. Check the controller board is there (the controller node needs it):
```bash
ls -l /dev/rrc
```
4. Enter the ROS 2 container (ROS 2 Humble):
```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh
```
5. Check the main topics, then the battery (millivolts):
```bash
ros2 topic list | grep -E "servo|cmd_vel|ascamera|scan|battery"
ros2 topic echo /ros_robot_controller/battery --once
```
For reference: 7.97–7.98 V on 2026-11-16 worked fine; the 2026-11-17 session ended on a low-battery warning.

**After every power cycle:** repeat steps 1–5, including the battery check.

## 3. See what the camera sees

**Where:** laptop browser, while connected to the hotspot

**Steps:**

1. Open `http://192.168.149.1:8080` and pick the colour topic, or go straight to:
```
http://192.168.149.1:8080/stream?topic=/ascamera/camera_publisher/rgb0/image
```

## 4. Copy our code onto the robot

The scripts must sit in the container's `/home/ubuntu` with the same layout as `robot_home/`. `approach_pick.py` reads `~/poses.json`, which `jog.py` writes next to itself.

**Where:** laptop WSL (step 1), then the Pi (steps 2–3)

**Steps:**

1. From the repo folder on the laptop, copy to the Pi:
```bash
cd /mnt/c/isaacsim/EC545/real_demo
scp -r robot_home pi@192.168.149.1:~/ec545_robot_home
```
2. SSH into the Pi:
```bash
ssh pi@192.168.149.1
```
3. On the Pi, copy into the container. `/.` copies the folder's contents. This doesn't touch an existing `~/poses.json`:
```bash
docker cp ~/ec545_robot_home/. MentorPi:/home/ubuntu/
```
4. Enter the container and check:
```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh
ls ~ ~/perception
```

## 5. Demo: pick the cube step by step (`jog.py`)

This replays the pick taught on 2026-11-16. It moves the arm only. **NOT previewed in sim.**

Setup: a 30 mm cube on the table in front of the robot, at the spot the poses were taught (about 16.4 cm ahead). The camera can't see it there.

**Where:** inside the MentorPi container

**Steps:**

1. Start the jog tool:
```bash
python3 ~/jog.py
```
2. Type these at the `jog.py` prompt, one at a time. Each move asks before it runs.
```
r              (read all servos: commanded vs real position, temperature)
grip 201       (relieve the gripper from the boot value)
go home
poses          (should list "above" and "grasp"; if not, see "Teach the poses" below)
go above
go grasp
grip 400       (holds a 30 mm cube; 420 overshoots and heats)
go above
go home
grip 201       (release, over a soft surface)
q
```
3. Watch the gap between commanded and real position in `r`. About 12 pulses on the gripper means it's holding. The elbow (servo 3) normally sits about 10 pulses low under load.

**Teach the poses (if `poses` is empty):** jog one servo at a time (`<id> <delta>`, at most 30 pulses), then `save above` and `save grasp`. Reference values are in `poses_2026-11-16.json`.

Servo directions (higher pulse =): 1 base turns left · 2 shoulder up · 3 elbow up · 4 wrist up · 5 wrist rotates clockwise · 10 gripper closes.

Known `jog.py` issues: the stop-rule lock also blocks `grip` and `go home` (type `ok` to continue). Ctrl+C prints a harmless shutdown error.

## 6. Camera estimate (`estimate_once.py`, listens only)

At the boot pose the camera can't see closer than about 22 cm. Slide the cube about 10 cm forward from the grasp spot.

**Where:** inside the MentorPi container

**Steps:**

1. Run one estimate:
```bash
cd ~/perception && python3 estimate_once.py
```
2. Check the printed lines before trusting the numbers: `depth at image centre` (should match a ruler), `surface fit` (normal close to [0, 0, 1]), and RGB/depth sizes equal.

Measured 2026-11-16/17 (details in `docs/`):

- Repeatable to under 1 mm; forward error about 5 mm; sideways spacing 2–5 % short.
- Height within 1 mm; footprint 2–4 mm short; worse beyond about 35 cm.
- Camera rate 6–9 Hz, with stalls up to 0.75 s.
- Cube vs cylinder classification is unreliable.

## 7. Drive to the cube and pick (`approach_pick.py`): NOT RUN

This moves the wheels. Run the wheel tests on a stand first, then run it on the floor with clear space.

**Where:** inside the MentorPi container

**Steps:**

1. Look only (no motion): where the cube is, and how far from the stop-here target (x 0.2637, y −0.0078 m):
```bash
cd ~/perception && python3 approach_pick.py --look
```
2. Wheel tests: 5 cm forward, then 5 cm left. Watch the robot.
```bash
python3 approach_pick.py --wheel-test x
python3 approach_pick.py --wheel-test y
```
3. Approach, then approach + pick (asks before every move):
```bash
python3 approach_pick.py
python3 approach_pick.py --pick
```
Built-in stops: 0.05 m/s; stops if the cube is lost, the error grows, odometry doesn't change, or after 0.8 m in total.

## 8. Shut down

1. Quit scripts (`q` in `jog.py`, Ctrl+C elsewhere), then `exit` the container and the SSH session.
2. If the gripper holds something, release it first over a soft surface (`grip 201`).
3. On the Pi (not in the container): `sudo shutdown now`. Wait until the green light stops blinking (~20 s), then turn the power switch off (used 2026-11-20).
4. Charge only with the robot **off** (Hiwonder manual: "Do not operate the robot and charge the battery at the same time"; recharge below 7.0 V).

## Troubleshooting

| Symptom | What helped |
|---|---|
| Arm doesn't turn on / no beep; `/dev/rrc` missing; `sudo dmesg` shows `error -71` on `usb 1-1` | The board's USB link failed. `sudo shutdown now`, switch off, **move the board's USB cable to another USB port on the Pi** (fixed it 2026-11-20; reseating fixed it once on 11-19), power on. Tape the cable so it can't move |
| `/ros_robot_controller` node running but `/ros_robot_controller/battery` (and `imu_raw`) silent | The board stopped sending; wheels and arm may not respond either. A Pi reboot doesn't clear it: full power cycle with the main switch (2026-11-20) |
| Pick fails with `/kinematics/set_pose_target not available` | Hiwonder's start-up doesn't launch the IK service. Every session, in a second container shell: `ros2 launch kinematics kinematics_node.launch.py` (leave it running) |
| Wheels don't move but `/odom` changes | `odom_raw` is the *commanded* velocity integrated (Hiwonder `odom_publisher_node.py`, no encoders). The motors stalled at ~0.06–0.08 m/s on a low battery (7.25 V): charge, use `--speed 0.75` or more (2026-11-20) |
| A `python3 - <<'PY'` script stops at `input()` with `EOFError` | The heredoc is the script's stdin. Save it to a file (`cat > x.py <<'PY' … PY`) and run `python3 x.py` |
| Watch the arm camera | Browser on the hotspot: `http://192.168.149.1:8080` (Hiwonder's web_video_server; adds some CPU load) |
| Gripper warm right after boot | Boot value 150 pushes on the open stop at ~201: `grip 201` |
| Elbow sits ~10 pulses below its command | Known weak servo (HX-06L); stable, 31–35 °C. Not a battery effect |
| "No coloured object found" | Cube too close (blind zone below ~22 cm at boot pose): slide it forward |
| Robot beeps several times | Seen together with low battery on 2026-11-17 (UNVERIFIED that it's the low-battery alarm): check `/ros_robot_controller/battery` and charge |

## Interfaces used (real robot, read 2026-11-16)

| Use | Name |
|---|---|
| Drive | `/controller/cmd_vel` |
| Arm / gripper | `/servo_controller` (pulses 0–1000 = 240°) |
| Commanded positions | `/controller_manager/servo_states` (46 Hz; commands, **not** measured) |
| Measured positions | service `/ros_robot_controller/bus_servo/get_state` |
| Battery | `/ros_robot_controller/battery` (mV; board alarm set at 6,900 in the driver, manual says recharge below 7.0 V) |
| Arm IK | service `/kinematics/set_pose_target` (start by hand: `ros2 launch kinematics kinematics_node.launch.py`) |
| Camera | `/ascamera/camera_publisher/{rgb0/image, depth0/image_raw, depth0/camera_info}`, 640×400, depth `mono16` in mm |
| Lidar / odom | `/scan` (10 Hz), `/odom` (heading drifts ~0.6°/min parked). `/odom` = EKF of `odom_raw` (commanded velocity integrated, not encoders) + `odom_rf2o` (lidar) + IMU |

# Hand-off to SY: real-robot testing of the clear-the-lane mission (2026-11-20)

From CJ. The session on 2026-11-20 (evening) at the RASTIC lane, and what to test next.
**Updated after the last run that evening: v4 cleared 3/3 cubes (videos).**
Full procedure and rules: `real_demo/HARDWARE_TEST_v0_v2.md`. Robot start-up and connection: `real_demo/README.md`.

## 1. Where things stand

| Item | Result 2026-11-20 |
|---|---|
| Phase 1, interfaces | Pass. Camera 0.105 m ahead / 0.246 m up of `base_footprint`; wrist TF OK; joint states 46 Hz |
| IK service `/kinematics/set_pose_target` | **Not started by the robot's boot.** Start it by hand every session (section 3, step 4). Without it every pick fails (`not available`) |
| Cube estimate (`estimate_once.py`) | Pass. Blue cube at 30.6 cm read 27.7 x 25.8 x 29.4 mm. Shape label says "cylinder" (fill 0.88 vs split 0.90); the lane mission doesn't use the shape |
| Phase 3, arm side poses (123 right, 869 left) | Pass, gripper clear of chassis and wheels |
| Phase 4, wheel tests | **Skipped (CJ's decision)** |
| Lane detection at the start spot | Lane found. **Width read 0.340 m** (sim lane 0.39-0.41): measure this lane tape-centre to tape-centre at ~60 cm ahead |
| Vision processing time on the Pi | **0.9-1.8 s per frame** (sim ~0.1 s) |
| Purple target line | **Not detected yet** (purple colour range only tuned in sim). Not checked with the robot near the purple line |
| v0 (`clear_lane_v0.py --real`) | **Success**: cubes cleared. Did **not** stop at the target (purple not seen) |
| v2 at `--speed 1.0` | Hit the blue cube; ran into the green one, missed it, went back and missed the spot |
| v4 (`clear_lane_v4.py`) | **3/3 cubes cleared, `DONE` in ~2 min at `--speed 0.75`** (19:35). Each pick started with the base 1.0–1.3 cm from the pick spot; arm real vs commanded within 14 pulses. The last cube was handed over late (0.21 m, 1.65 s old frame), pushed, then re-found by backing up + a wide look and picked |
| v4 at `--speed 0.5` | Wheels stalled (commands ~0.06–0.08 m/s, battery 7.25 V) while `/odom` kept counting: odometry is the *commanded* velocity, not measured |
| Board | USB dropped once (`error -71`, fixed by moving the cable to another Pi port); once the driver ran but the board sent nothing (battery + IMU silent): full power cycle |

Why v2 failed: it judged the cube distance from a frame that was ~1-2 s old (25-50 cm at full speed) and handed over to
the arm at 0.42 m, so the cube was already in the camera's blind zone (< ~22 cm at the boot pose).

## 2. v4 (what to test)

`simulation/mission/clear_lane_v4.py` = v2 plus:
1. Vision uses every 2nd pixel (`VISION_STRIDE = 2`): lane detection 3-6x faster offline on the two real frames of 2026-11-17, cube positions unchanged within 1 mm.
2. Lag compensation: each cube is put into odometry with the pose at the frame's time; its distance is re-computed from the current pose 20 times a second. Slow-down and hand-over use that.
3. Hand-over at 0.65 m (`HANDOFF_X`, v2 0.42 m): the arm starts tracking the cube while it is still in view.
4. The CRUISE log lines print `vision age` (seconds between the frame and now). Note these values.

5. Live grab: the moving approach stops 10 cm from the pick spot; then still → aim → fresh frame → correct, until the cube is within 1.2 cm of the grasp spot.
6. Re-find / back up: a missed look tries a wide look from the boot pose; a cube closer than 0.30 m and not in view → back up 8 cm (twice at most); still lost / no IK → back to LOOK.
7. Stops after `--cubes 3` (default). The purple target is OFF unless `--park` (purple isn't detected on the real floor yet).
8. Look after place (`LOOK_AFTER_PLACE`): arm home + a still LOOK before cruising on. **Added after the 3/3 run, not run yet** — this is the first thing to test.
9. Recording in `rec_v4_<time>/` next to the log (frames + `snapshots.csv`); `--real` also logs commanded vs real arm pulses at each grab.

## 3. Steps (from SSH, every time the robot restarts)

**Where:** laptop WSL (your laptop prompt, not `pi@raspberrypi`), laptop on the robot's `HW-` hotspot. Robot on the battery (never battery and bench supply together).

1. Power on. Wait for the arm to move to its boot pose and the **beep**.
2. SSH in and check the controller board:
```bash
ssh pi@192.168.149.1
ls -l /dev/rrc
```
   `/dev/rrc` missing (no beep, arm doesn't home) -> section 5.
3. Enter the container, check the board is sending (battery in millivolts, write it down; IMU ~43 Hz, Ctrl+C):
```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh
ros2 topic echo /ros_robot_controller/battery --once
ros2 topic hz /ros_robot_controller/imu_raw
```
   Silent → section 5. Below ~7,000 → charge first (robot off).
4. **Second laptop WSL window:** start the IK service and leave it running:
```bash
ssh pi@192.168.149.1
docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh
ros2 launch kinematics kinematics_node.launch.py
```
   First window: `ros2 service list | grep set_pose_target` must list it.
5. v4 is already in the container (CJ, 2026-11-20). Only to update it from your clone (laptop WSL, then the Pi window):
```bash
scp /mnt/c/isaacsim/EC545/simulation/mission/clear_lane_v4.py pi@192.168.149.1:~/
```
```bash
docker cp ~/clear_lane_v4.py MentorPi:/home/ubuntu/ec545/simulation/mission/
```
   (The rest of the code is already in the container at `~/ec545`.)
6. Optional, for tuning the target later: purple check (robot carried to ~0.5 m before the purple line, tape visibly in the camera view; nothing moves):
```bash
cd ~/ec545/real_demo/robot_home/perception
python3 lane_detect.py --save lane_frames
```
   Note whether `target (purple)` shows a distance. The saved frame is needed to tune purple.
7. Robot at the start spot (centred, ~30 cm behind the blue start line), cubes at ~0.5 / 1.0 / 1.5 m. Dry run (nothing moves):
```bash
cd ~/ec545/simulation/mission
python3 clear_lane_v4.py --real --dry
```
   Type `YES`. Pass: `lane ok True`, cubes listed.
8. Run, one person at the power switch, one filming:
```bash
python3 clear_lane_v4.py --real --speed 0.75
```
   `--speed 0.5` stalled the wheels on a low battery. Try `--speed 1.0` only after 0.75 runs clean.
   Keep the space **behind** the robot clear too (it may back up).
   **Ctrl+C at once** if it hits a cube, the body crosses the tape or the arm hits anything.
9. Battery again after each run.

## 4. Get the logs off the robot (send them to CJ)

Pi window (`exit` the container first):
```bash
docker cp MentorPi:/home/ubuntu/ec545/simulation/mission ~/mission_logs
docker cp MentorPi:/home/ubuntu/ec545/real_demo/robot_home/perception/lane_frames ~/lane_frames
```
Laptop WSL:
```bash
mkdir -p /mnt/c/isaacsim/EC545_robot_logs
scp -r pi@192.168.149.1:~/mission_logs pi@192.168.149.1:~/lane_frames /mnt/c/isaacsim/EC545_robot_logs/
```

## 5. Known problems and fixes

| Symptom | Fix |
|---|---|
| No beep, arm doesn't home, `/dev/rrc` missing, battery topic missing | The controller board's USB link failed (`dmesg`: `error -71`). `sudo shutdown now`, main switch off, reseat the board's USB cable at both ends **or move it to another USB port on the Pi**, power on. Moving the port fixed it on 2026-11-20. Tape the cable so it can't move |
| `/kinematics/set_pose_target` missing / `not available` at PICK | Section 3, step 4 |
| Battery topic and `imu_raw` silent although `/ros_robot_controller` runs | The board stopped sending; wheels/arm may not respond. Full power cycle (shutdown, switch off 10 s, on) |
| Robot doesn't move but the log says it drove | Odometry is the commanded velocity (no encoders): the motors stalled. Charge / use `--speed 0.75` or more |
| `docker exec ... ls` shows nothing after copying | Check the prompt: the `tar`/`scp` must run on the laptop, not on the Pi (`pi@raspberrypi`) |
| A `python3 - <<'PY'` script stops at `input()` with `EOFError` | Save the script to a file (`cat > x.py <<'PY' ... PY`) and run `python3 x.py` |
| `terminate called without an active exception` at the end of a run | Clean-up bug at exit; the wheels are stopped before it |
| Battery reads ~7,000 | Charge it. Hiwonder's manual: recharge below 7.0 V; don't run and charge at the same time |

## 6. Rules

- One person at the power switch whenever anything moves. Ctrl+C stops the mission and the wheels.
- Gripper between 200 and 700 (`--real` uses open 201 / close 400).
- Never request voltage or torque state from the bus-servo service (it crashes the driver).
- Never run on the battery and a bench supply at the same time.

## 7. Report to CJ

```
Date / who:
Battery start / end (mV):
/dev/rrc ok at start?:
Purple seen near the line?:     yes / no (frame saved?)
Lane width measured with tape:  m (detector said 0.340)
v4 dry run:                     ok / what
v4 runs:                        speed, cubes cleared, hit anything?, vision age values, LOOK after each PLACE ok?
Files:                          terminal output, clear_lane_v4_*.csv, lane_frames, video
```

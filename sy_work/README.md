# sy_work: SY's grasp bench, patched clear_lane_v10 and the Dec 5 robot logs

## Purpose

This folder collects SY's EC545 work of 2026-12-05 in one place. It only ADDS files.
Nothing in CJ's folders (`simulation/`, `real_demo/`, `r6_test/`) is changed.

What it holds:

- a static grasp bench for the real arm (written, not run on the robot yet),
- three patched copies of CJ's `simulation/mission/clear_lane_v10.py` (repo commit `ed48201`) with their diffs and offline tests,
- the stdout logs and CSV logs of the six real-robot runs of Dec 5,
- short notes with the findings (`notes/findings_2026-12-05.md`).

Sources: the result files `result_TASK_217` to `result_TASK_232` of SY's laptop hand-off folder (not in this repo).
"TASK_2xx" below refers to those result files.

## Folders

| folder | content |
|---|---|
| `bench/` | `bench_grasp.py` (static grasp bench: arm only, no wheel motion), `summarize_bench.py` (tables from the bench CSVs). **The bench has NOT been run on the robot yet.** It was tested only on the laptop with a mock (fake rclpy / fake v10 / fake servo reader) (TASK_221). |
| `patches/` | `clear_lane_v10_sy.py`, `clear_lane_v10_sy2.py`, `clear_lane_v10_sy3.py`, their `.diff` files, and two offline tests: `test_regrip.py` (TASK_229) and `test_queue_retry.py` (TASK_231). |
| `logs_2026-12-05/` | `run_v10_*.txt` and `run_v10sy_*.txt` (stdout of each run), `clear_lane_v10_*.csv` (mission CSV log of each run). The CSV time in the name is the robot clock. The `.txt` time is laptop time. |
| `notes/` | `findings_2026-12-05.md`: geometry, lane numbers, the drop-out finding, the re-grip crash, the sim lateral eval, power and CPU notes. |

### Snapshot folders NOT included (kept on the laptop only)

The `rec_v10_*` snapshot folders (PNG frames + snapshots.csv) total 152 MB, which is too big for this repo.
They are kept on SY's laptop only, in `C:\isaacsim\lander_pi_project\ec545_logs_dec5\`:

| folder | size | files | run |
|---|---|---|---|
| rec_v10_103318 | 20.1 MB (20568 KB) | 25 | run_v10_1701 (v10 a49b4c23, older v10) |
| rec_v10_103843 | 9.1 MB (9284 KB) | 13 | run_v10_1707 (v10 522c1cb) |
| rec_v10_104303 | 13.0 MB (13352 KB) | 17 | run_v10_1711 (v10 522c1cb) |
| rec_v10_110017 | 21.5 MB (21976 KB) | 27 | run_v10sy_1729 (sy) |
| rec_v10_110703 | 13.9 MB (14220 KB) | 17 | run_v10sy_1735 (sy, crash) |
| rec_v10_111722 | 74.2 MB (75932 KB) | 86 | run_v10sy_1746 (sy2) |

## How the runs were done on the robot (as in TASK_221 / 226 / 230 / 232)

Network: laptop WSL on the robot's hotspot, Pi at `192.168.149.1` (user `pi`).
ROS runs in the docker container `MentorPi` (user `ubuntu`). The code lives in the container at
`/home/ubuntu/ec545/simulation/mission` (mission) and `/home/ubuntu/ec545/real_demo/robot_home` (perception, servo_check).

**User's gates:** the arm or the wheels move only when the user is watching and has typed "진행해" ("go") for that one run.
A dry run (`--dry`) first. One run per go. The user can stop at any time ("정지").
Emergency stop used in the runs: `pkill -INT -f clear_lane`, after 3 s `pkill -KILL -f clear_lane`, then 5x `ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist {}`.

1. The IK service must be running (the robot boot does not start it). In a second container shell:
   `ros2 launch kinematics kinematics_node.launch.py`
   (in the runs, this was started in the background: `docker exec -d -u ubuntu -w /home/ubuntu MentorPi zsh -ic "nohup ros2 launch kinematics kinematics_node.launch.py > /home/ubuntu/kinematics_task224.log 2>&1"`).
   Check: `ros2 service list | grep kinematics` shows `/kinematics/set_pose_target`.
2. Copy the patched file into the mission folder under its OWN name (CJ's `clear_lane_v10.py` is never overwritten):
   laptop `scp -p` to a Pi staging folder, then `docker cp <file> MentorPi:/home/ubuntu/ec545/simulation/mission/clear_lane_v10_sy3.py`.
3. Dry run (one LOOK, nothing moves; only zero Twists are sent):
   ```
   ssh pi@192.168.149.1 'docker exec -u ubuntu -w /home/ubuntu/ec545/simulation/mission MentorPi zsh -ic \
     "echo YES | LANE_COLOR=yellow OPENBLAS_NUM_THREADS=1 timeout 120 python3 -u clear_lane_v10_sy3.py --real --dry --drop-out 0.080 2>&1 | tail -30"'
   ```
4. Real run (only after the user's go; the user watches):
   ```
   ssh pi@192.168.149.1 'docker exec -d -u ubuntu -w /home/ubuntu/ec545/simulation/mission MentorPi zsh -ic \
     "echo YES | LANE_COLOR=yellow OPENBLAS_NUM_THREADS=1 timeout 600 python3 -u clear_lane_v10_sy3.py --real --speed 0.75 --drop-out 0.080 2>&1 | tee run_v10sy_<HHMM>.txt"'
   ```
   Notes:
   - `echo YES |`: `--real` asks "type YES to continue" (v10:2070-2071). With stdin piped, the keyboard HELP call is not available.
   - `LANE_COLOR=yellow`: the Dec 5 lane is yellow tape; without it the detector looks for BLUE lines and finds no lane (TASK_224 dry run 1: "ABORT (no lane)").
   - `--drop-out 0.080`: see the drop-out finding in the notes.
   - `timeout`: 240 s for short runs (`--cubes 1/2`), 600 s for "clear all" runs.
   - Same pattern for `clear_lane_v10_sy.py` and `clear_lane_v10_sy2.py`.
5. Copy back: `run_v10sy_<HHMM>.txt`, `clear_lane_v10_<robot time>.csv`, `rec_v10_<robot time>/` from the mission folder (docker cp -> Pi -> scp).

### Grasp bench (`bench/`), not run yet

From TASK_221 (the paths are NOT verified on the robot):
```
scp -r ec545_bench pi@192.168.149.1:~/ec545_bench
ssh pi@192.168.149.1
docker cp ~/ec545_bench MentorPi:/home/ubuntu/
docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh
(2nd shell) ros2 launch kinematics kinematics_node.launch.py
cd ~/ec545_bench && python3 -u bench_grasp.py --tag A --offset 0 --trials 10      # first try: --look-only --trials 3
python3 summarize_bench.py .
```
It imports the unchanged `clear_lane_v10` from `--mission-dir` (default `/home/ubuntu/ec545/simulation/mission`) and replaces the cmd_vel publisher with a guard (zero Twists are dropped, a non-zero Twist ends the run). It asks for Enter before every trial. The arm moves, so the user's gate applies.

## Patch files: status

All three are full copies of CJ's `simulation/mission/clear_lane_v10.py` at repo commit **`ed48201`** (v10 r15) with SY's edits. Each SY edit carries an `SY` comment.

| file | md5 | based on | what it changes | TESTED ON ROBOT | user observation |
|---|---|---|---|---|---|
| `clear_lane_v10_sy.py` / `clear_lane_v10_sy.diff` (diff vs repo `ed48201`) | 7c51a4be... | `ed48201` | `DROP_OUT` 0.045 -> 0.080 m; IK fallbacks (0.035, 0.030) -> (0.060, 0.045); new `--drop-out M` option (0.030 .. 0.100) | **yes**: run_v10sy_1729 (2 blocks, DONE) and run_v10sy_1735 (crash, see sy2) | run 1729: both blocks clearly OUTSIDE the tape, the wheels never crossed the line ("perfect") |
| `clear_lane_v10_sy2.py` / `clear_lane_v10_sy2.diff` (diff vs `clear_lane_v10_sy.py`) | 5a4a08c8... | sy (= `ed48201` + drop-out) | (a) fixes the crash `'%.0f' % None` in `track_pick` ("kept this grip" line, v10:1523-1527) -> prints "n/a"; (b) square rule: a turned grip within `SQUARE_TOL` 8 mm of the first width is kept (`--square-tol`); (c) no touch on a re-grip -> open, lift, back to LOOK (once; then the first grip is kept); (d) `--wide-mm` option (default 46 unchanged) | **yes**: run_v10sy_1746 (5 of 8 cleared, stopped by the user); no crash | not recorded in the result file (the user's stop ended the task before asking) |
| `clear_lane_v10_sy3.py` / `clear_lane_v10_sy3.diff` (diff vs `clear_lane_v10_sy2.py`) | 55803d53... | sy2 | object memory in odometry (merge 30 mm, "gone" rule), one retry per failed object (BLOCKED -> wrist 90 deg + fingertips 3 mm higher; other failures -> same wrist), camera look before the retry, drive back to an object left behind, DONE only when nothing is pending, a guard that refuses a detour that would take the body outside the line (robot stops), `--no-memory` option | **yes, once** (result_TASK_232, laptop time 2026-12-05 18:18 ET; the task calls it the Dec 6 run). Not tested by CI. | see below |
| `test_regrip.py` | 7bad328e... | - | offline test of the re-grip loop, old vs new (6 cases) | laptop only: ALL PASS | - |
| `test_queue_retry.py` | 838df9a9... | - | offline test of the sy3 memory / retry functions with a stub world (9 cases) | laptop only: ALL PASS | - |

### The user's summary of the sy3 run (the user's words, translated)

> "Almost perfect: 3 objects on one line were cleared one after another; failed objects were mostly retried once and then worked (not all); when it pushed an object toward the body by mistake, backing up and finding it again worked well; the wheels touched the line exactly once."

**The run logs of that run (Dec 6) could not be fetched (the network to the robot was lost at ~18:21 ET); to be added later.**
The planned names were `run_v10sy_1818.txt` and the CSV / snapshots of robot time `114931` (`rec_v10_114931`), in the container mission folder.

## Runs of Dec 5 in `logs_2026-12-05/`

| stdout | csv | script | result (from the logs) |
|---|---|---|---|
| run_v10_1701.txt | clear_lane_v10_103318.csv | clear_lane_v10.py (older copy a49b4c23), `--cubes 1` | DONE 1 of 1; put down 0.045 m beyond the line |
| run_v10_1707.txt | clear_lane_v10_103843.csv | clear_lane_v10.py (522c1cb), `--cubes 1` | DONE 1 of 1; 1 miss then picked; put down 0.070 m beyond the line. **User observation: block ON the tape** |
| run_v10_1711.txt | clear_lane_v10_104303.csv | clear_lane_v10.py (522c1cb), `--cubes 2` | DONE 2 of 2; both first try; 0.070 m beyond the line. **User observation: blocks ON the tape** |
| run_v10sy_1729.txt | clear_lane_v10_110017.csv | sy, `--cubes 2 --drop-out 0.080` | DONE 2 of 2; 0.105 m beyond the line. **User observation: both clearly outside the tape** |
| run_v10sy_1735.txt | clear_lane_v10_110703.csv | sy, clear all | crash: `TypeError: must be real number, not NoneType` after 2 re-grips of object 1; 0 cleared |
| run_v10sy_1746.txt | clear_lane_v10_111722.csv | sy2, clear all | 5 cleared of 8 in the lane, 9 pick attempts (2 BLOCKED, 1 no contact, 1 no press); then lost the lane and cruised; stopped by the user (Ctrl+C) |

## Open issues

- The sy3 run logs (run_v10sy_1818, robot time 114931) are missing; they are still on the robot (not verified).
- The grasp bench has never run on the real robot (the real IK, camera and servo reader are untested with it).
- The real error behind the drop-out finding (odometry says 42 mm beyond the tape, the user saw the block on the tape) is not explained; 0.080 is fixed by observation, not by a measurement. The real yellow tape width is not measured.
- The sy3 detour guard: with lane_limit ~0.05 m almost every detour is refused, so an obstacle in the lane now stops the mission (ABORT) or makes that pick fail (by design of the guard; not tried with a real obstacle).
- The 30 mm merge and the "gone" rule of the sy3 memory are not tested against real camera noise.
- `vcgencmd get_throttled` = 0x50000 after runs (under-voltage / throttling has occurred since boot); cause not known.
- `joystick_control` on the Pi uses ~100 % of one CPU core during all runs.
- Which of the two changes CJ wants to take over into `clear_lane_v10.py` is CJ's decision (see the pull request).

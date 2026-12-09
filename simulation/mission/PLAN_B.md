# Plan B rescue mission

Plan B starts centered at the entry of a straight yellow-tape lane, facing inward. It records the entry pose in odometry, clears the nearest visible obstruction with v11-style side placement, and uses the v12 RGB-D cow detector to switch to rescue automatically. The launch takes no debris count or HELP input. It returns exit status `0` after verified entry placement and `2` after an incomplete run. The existing v11 and v12 launch commands are unchanged.

## Isaac Sim on BU SCC

Use the ROS/Isaac Sim SCC setup in [the handoff](../../HANDOFF_2026-12-08.md). From the updated checkout, run each command in its own terminal as appropriate.

```bash
cd /projectnb/ece601/EC601_Manimo/EC545
bash simulation/scc/isaacsim_ros.sh
```

Open `simulation/isaacsim/LanderPi_rescue_v4.usd` in Isaac Sim. With the timeline stopped, run this in the Script Editor. Choose `"far"`, `"midway"`, or `"clear"`. Reopen the original scene before switching layouts. The layout script arranges the saved arena in memory.

```python
import runpy
runpy.run_path("/projectnb/ece601/EC601_Manimo/EC545/simulation/scene_setup/build_plan_b_arena.py",
               init_globals={"SCENARIO": "midway"})
```

Press **Play**, then start the ROS bridge and mission from the checkout in separate shells.

```bash
bash simulation/scc/ros_run.sh ros2 launch simulation/ros2_bridge/landerpi_sim_scc.launch.py
```

```bash
bash simulation/scc/ros_run.sh env LANE_COLOR=yellow python3 simulation/mission/plan_b.py
```

The layout script starts the tape at the robot's recorded entry. It places the cow 1.68 m down the lane behind three blocks in `far`, at 1.03 m with two blocks in front and one behind in `midway`, and at 0.64 m with an open approach in `clear`. Restart the bridge after each Isaac Sim Stop → Play cycle. Run the mission with live camera, joint and odometry feedback. It does not read scene truth.

## Real LanderPi

Deploy both mission files from the same updated checkout. From the checkout on the laptop, run the commands below. Compare the hashes from the laptop and the running container before the run.

```bash
sha256sum simulation/mission/plan_b.py simulation/mission/plan_b_ros.py
scp simulation/mission/plan_b.py simulation/mission/plan_b_ros.py pi@192.168.149.1:~/
ssh pi@192.168.149.1
```

On the Pi host, run one line at a time.

```bash
docker cp ~/plan_b.py MentorPi:/home/ubuntu/ec545/simulation/mission/plan_b.py
docker cp ~/plan_b_ros.py MentorPi:/home/ubuntu/ec545/simulation/mission/plan_b_ros.py
docker exec MentorPi sha256sum /home/ubuntu/ec545/simulation/mission/plan_b.py /home/ubuntu/ec545/simulation/mission/plan_b_ros.py
docker exec -it -u ubuntu -w /home/ubuntu MentorPi zsh
```

Start IK in its own MentorPi shell.

```bash
ros2 launch kinematics kinematics_node.launch.py
```

In a second MentorPi shell, run one line at a time.

```bash
cd ~/ec545/simulation/mission
LANE_COLOR=yellow python3 plan_b.py --real
```

Follow the [mission handoff](../../HANDOFF_2026-12-08.md). Use a level floor, a person at the switch while the wheels can move, and one power source at a time. Type `YES` when the robot and operator are ready. The real gripper commands stay within 200–700 pulses. Servo read-back requests position and temperature only.

## Arena and tolerances

Distances are in metres and angles are in degrees. Run `python3 simulation/mission/plan_b.py --help` for all flags.

| Flag | Default | Meaning |
| --- | ---: | --- |
| `--rescue-distance` | 0.65 m | Maximum forward distance to auto-trigger |
| `--rescue-lateral`, `--rescue-bearing` | 0.05 m, 10° | Maximum lateral offset and bearing from directly ahead |
| `--grasp-distance`, `--grasp-tolerance` | 0.19 m, ±0.016 m | Cow center distance from the base at pickup |
| `--grasp-attempts` | 2 | Maximum attempts with a new cow observation before each |
| `--clearance` | 0.020 m | Margin on the checked footprint, including the carried cow during the turn and return |
| `--camera-age`, `--floor-age` | 1.5 s, 55 s | Maximum age of a fresh frame and of supporting observed floor cells. Return checks cap supporting evidence at 10 ROS seconds and acquire a fresh frame for each step. |
| `--drive-step` | 0.12 m | Maximum distance between checked navigation stops |
| `--arrival`, `--heading` | 0.032 m, 4° | Position and heading tolerances at the recorded entry |
| `--drop-offset FORWARD LEFT` | `-0.18 0.0` | Drop center relative to the recorded inbound pose. Negative forward is outside the lane entrance, in front of the gripper on return. |
| `--drop-half-size FORWARD LEFT` | `0.10 0.09` | Half dimensions of the entry drop zone. The cow's footprint must fit inside it. |

Leave visible clear floor on both sides near pickup for the turning sweep. Stage a free floor area at the entry drop center and keep the arena unchanged during a normal run. The arm must be able to reach the selected center from the recorded entry when facing outward. The mission stops with a reason if perception cannot establish clearance or the arm cannot reach a target pose.

Each run writes `simulation/mission/runs/plan-b_*/mission.csv` plus RGB-D snapshots unless `--no-rec` is given. The event log includes the entry pose, trigger, grasp attempts, checked turnaround, arrival, release, and placement result. If return is blocked, the stopped robot keeps its carry pose for operator recovery.

## Verification

From the checkout, run the deterministic closed-loop simulator with:

```bash
python3 -B -m unittest discover -s simulation/mission -p 'test_plan_b.py' -v
```

| Scenario | Local result |
| --- | --- |
| Cow at the far end behind three blocks | Passed. Cleared all three and placed the cow in the entry zone. |
| Cow midway with debris beyond it | Passed. Cleared the last obstruction, then triggered rescue and left the farther block untouched. |
| Cow directly ahead and path clear | Passed. Triggered before the first base move. |
| Failed grasp | Passed. Stopped after two failed attempts and returned incomplete. |
| Low obstacle introduced after turnaround | Passed. Stopped before return motion, retained the cow, and returned incomplete. |

The deterministic simulator exercises the mission policy and floor-clearance geometry with idealized sensors and actuators. It also exercises uncertain visibility, stale evidence, loss of the cow, and an out-of-zone release. An end-to-end Isaac Sim run and a physical LanderPi run are pending.

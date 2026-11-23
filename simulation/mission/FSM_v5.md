# Clear-the-lane FSM (v5)

2026-11-22 · CJ, for Anshu (FSM owner)

The v5 clear-the-lane mission runs as nine states, from INIT to DONE: it looks, drives down the lane, picks each cube in
the lane, puts it outside the nearer lane line, and parks at the target line. Most failures send the robot back to
LOOK; six end the run in ABORT.

This describes the code as it runs on the robot today (`clear_lane_v5.py`, run with `--real --speed 0.75 --park`),
not a design. The lane lines and the target line are found by the camera's lane detection; their tape colour doesn't
change the states. `FSM.md` in this folder describes v2.

## State diagram

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> LOOK
    LOOK --> CRUISE: cube > 0.68 m, or no cube and no target
    LOOK --> APPROACH: cube ≤ 0.68 m
    LOOK --> PARK: no cube, target ≤ 0.80 m
    LOOK --> DONE: cube count reached (no --park)
    CRUISE --> APPROACH: cube ≤ 0.68 m
    CRUISE --> LOOK: target seen, lane lost, 60 s
    APPROACH --> LIVE_LOOKS: 0.15 m left
    LIVE_LOOKS --> PICK: within 2 cm
    PICK --> PLACE: cube held
    PLACE --> LOOK: placed
    LIVE_LOOKS --> LOOK: retry (cube lost, base not settled)
    PICK --> LOOK: retry (no reach, empty grip)
    PARK --> DONE: arrived
    DONE --> [*]
    LOOK --> ABORT: no frame, lane never seen, over 4.0 m, 60 looks
    CRUISE --> ABORT: over 4.0 m
    PLACE --> ABORT: drop spot out of reach
    ABORT --> [*]
```

## States

Each state prints a `[STATE]` line and writes a row to the run's CSV log, so every transition can be read back after a
run.

| State | What the robot does | Leaves when | Goes to |
| --- | --- | --- | --- |
| INIT | Arm to the boot pose, gripper open | Arm in place | LOOK |
| LOOK | Stops, waits 0.4 s, takes one camera frame: lane lines, cubes (inside or outside the lane), target line. Remembers cubes already outside the lane | Nearest cube in the lane is farther than 0.68 m | CRUISE |
| | | Nearest cube in the lane is within 0.68 m | APPROACH |
| | | No cube in the lane, target line within 0.80 m | PARK |
| | | No cube in the lane, no target line | CRUISE |
| | | Cube count reached (`--cubes N`; without `--park` the default is 3) | DONE |
| CRUISE | Drives down the lane without stopping, steering from the newest camera frame and heading for the nearest cube in the lane; pauses the wheels if it gets 0.15 m past where that frame was taken | A cube comes within 0.68 m | APPROACH |
| | | Target line within 0.80 m; no lane frame for 2 s after 0.40 m on the remembered lane; 60 s | LOOK |
| APPROACH | Drives to the pick spot while the arm keeps the camera on the cube | 0.15 m from the pick spot | LIVE LOOKS |
| LIVE LOOKS | Up to 6 rounds: stop, aim the camera at the cube, take a fresh frame, drive the remaining distance slowly | Base within 2 cm of the pick spot | PICK |
| PICK | Works out the arm pose, turns the wrist so the jaws close on two faces, goes down, closes the gripper, checks it is holding, lifts | Cube held and lifted | PLACE |
| PLACE | Carries the cube to the nearer lane line with the body inside the lane, watches the drop spot, moves it along if a cube is already there, puts the cube down 4.5 cm past the line, opens, lifts the jaws straight up | Cube placed; arm back to the boot pose | LOOK |
| PARK | Drives on until the robot's centre is 0.20 m past the target line | Arrived | DONE |
| DONE | Stops the wheels; run ends | | |
| ABORT | Stops the wheels; run ends | | |

APPROACH, LIVE LOOKS and PICK are one function in the code (`track_pick`); PLACE is `carry_place`; LOOK and PARK sit
in the main loop.

## Failure paths

A lost or unreachable cube is retried from a fresh LOOK; the run only ends early when the robot can't see the lane,
has gone too far, or is stuck holding a cube it can't put down.

| Trigger | In state | Goes to |
| --- | --- | --- |
| Cube not seen in a live look: tries a wide look from the boot pose, then backs up 8 cm (at most twice, only if the cube is under 0.30 m away) | LIVE LOOKS | LOOK, if still not found |
| Base still more than 3 cm from the pick spot after 6 live looks | LIVE LOOKS | LOOK |
| No arm pose reaches the cube | PICK | LOOK |
| Gripper closed on nothing (stopped less than 6 pulses short of its command) | PICK | Opens, then LOOK |
| No lane frame for 2 s after 0.40 m on the remembered lane, or 60 s in CRUISE | CRUISE | LOOK |
| No arm pose reaches the drop spot, even 3.5 or 3.0 cm past the line | PLACE | ABORT, cube still held |
| No camera frame | LOOK | ABORT |
| Lane never seen with both lines | LOOK | ABORT |
| More than 4.0 m of forward travel | LOOK, CRUISE | ABORT |
| 60 LOOKs in one run | LOOK | ABORT |
| Ctrl+C | Any | ABORT |

Every exit, DONE and ABORT included, sends a zero-speed command to the wheels.

## Notes for the FSM owner

The states are not one state variable in the code: they are functions and branches of the main loop, so the FSM can
be drawn from the `[STATE]` log lines without changing the code.

- **Options that change the graph.** Without `--park` the run ends in DONE after 3 cubes and never parks. `--steps`
  replaces CRUISE with FOLLOW (step 0.15 m, stop, look) and an older step-by-step approach; it is not used on the robot.
- **v5b.** Same states and transitions. It changes only how LOOK and CRUISE remember the lane, and it ignores a line
  across the lane within 1.0 m of the start, so a start line isn't taken for the target.

| Setting | Value |
| --- | --- |
| Hand-over from CRUISE to APPROACH | 0.68 m to the cube |
| Live looks start | 0.15 m from the pick spot |
| Grasp tolerance | 2 cm |
| Target line seen within | 0.80 m |
| Park depth | 0.20 m past the target line |
| Forward travel limit | 4.0 m |
| Live looks per cube | at most 6 |
| Back-ups per cube | at most 2, 8 cm each |

Open questions for the team FSM:

- [ ] The check before PLACE that the cube is still held only logs: a reading for an empty gripper hasn't been measured yet.
- [ ] A cube very close to a lane line: park next to it, pick it, shift only a little if needed, and put it down (CJ's note for a later version; not in v5).
- [ ] Three cubes in a row across the lane: after the first is placed, the others may sit in the camera's blind zone. Not tested.
- [ ] Owner per state: to be agreed by the team.

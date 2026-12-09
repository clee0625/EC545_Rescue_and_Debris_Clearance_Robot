# MOOVERS Mission Finite State Machine (FSM)

> **Project:** EC545 — Rescue and Debris Clearance Robot  
> **Robot:** Hiwonder LanderPi  
> **Purpose:** Document the mission-level FSM used by MOOVERS (MObile Obstacle-clearance Vehicle for Emergency Rescue Service), as shown in the team's final demo presentation.

## 1. Mission overview

MOOVERS has two main mission phases:

1. **CLEARING:** Survey the lane, detect debris blocks, approach and pick them up, then place them beyond the lane line.
2. **RESCUE:** When HELP is raised, travel from the main lane into the side lane, reach and grasp the rescue target (represented by a toy cow), carry it back, and place it beyond the clearing lane's end line.

The robot uses a Raspberry Pi 5 and ROS 2. Its hardware includes a mecanum mobile base, a 5-DOF arm, a gripper, and an RGB-D camera mounted on the arm. The mission node contains the FSM, perception, object memory, whole-arena map, and rescue planner.

## 2. CLEARING phase

### States

| State | Responsibility |
|---|---|
| `INIT` | Move the arm to its boot pose. |
| `SURVEY` | Count the debris blocks in the lane. |
| `LOOK` | Update lane and block memory, then rescan. |
| `CRUISE` | Drive down the lane. |
| `APPROACH` | Drive to the selected block's pick spot. |
| `LIVE LOOKS` | Take up to six fresh looks at the target. |
| `PICK` | Grasp the cube, check the grip, and return the arm home. |
| `PLACE` | Put the held cube beyond the lane line. |

### Main transitions

The presentation identifies the following transition conditions:

- The goal count is set after the survey.
- From `LOOK`, continue toward `CRUISE` when `dCube > 0.68 m` or no cube is available; use the closer-target path when `dCube ≤ 0.68 m`.
- The approach/pick sequence includes a `0.15 m` distance-to-cube condition.
- The live-look sequence allows up to six fresh looks.
- The presentation shows a `≤ 2 cm` condition associated with the grasp/pick sequence.
- After a confirmed cube hold, proceed to `PLACE`.
- After the cube is placed, update the cleared-goal count. Continue clearing until the goal count is cleared.

The slide gives the state responsibilities and several guards, but it does not fully specify every transition label or the exact implementation-level meaning of every distance condition. Those details should be checked against the mission source code before building the formal model.

## 3. HELP event and transition to RESCUE

HELP can be raised from any clearing state. The presentation describes HELP as being received through the microphone or by dropping a block near the robot; the system architecture also describes a separate listener thread that raises a HELP event in the control loop.

**HELP behavior:**

- Stop the wheels and arm at the next control-loop check.
- HELP preempts the clearing mission.
- **Exception:** if the robot is already performing a put-down, that put-down finishes first.
- After the clearing-side HELP handling, the mission proceeds to the rescue behavior.

The model must preserve the put-down exception. It should not model HELP as an unconditional instantaneous transition out of every state.

## 4. RESCUE phase

The final demo presentation describes the rescue sequence in these steps:

| Sequence | Rescue activity |
|---|---|
| 1 | Travel to the junction along the main lane. |
| 2 | Turn, find the side lane, and enter it at 90°. |
| 3 | Drive toward the cow and stop 0.21 m short. |
| 4 | Grab the cow and check jaw closure. |
| 5 | Back out, turn, and carry the cow back through a 90° turn. |
| 6 | Continue past the end line until the robot body is 3 cm beyond it. |
| 7 | Put the cow down beyond the end line. |

The presentation also identifies two terminal/failure states:

- **`ABORT`:** stop the wheels.
- **`DONE`:** stop the wheels and return the arm home.

The slide does not provide explicit symbolic names for each intermediate rescue activity. The table above therefore uses descriptive activity labels, not claimed source-code state identifiers. The exact rescue transition structure should be aligned with the implementation before formal verification.

## 5. FSM overview

The Mermaid diagram below is a readable, mission-level summary. It intentionally uses descriptive rescue nodes where the presentation does not specify implementation state names.

```mermaid
flowchart TD
    subgraph CLEARING["CLEARING"]
        INIT["INIT: arm to boot pose"]
        SURVEY["SURVEY: count lane blocks"]
        LOOK["LOOK: update lane/block memory and rescan"]
        CRUISE["CRUISE: drive down lane"]
        APPROACH["APPROACH: drive to pick spot"]
        LIVE["LIVE LOOKS: up to 6 fresh looks"]
        PICK["PICK: grasp, grip check, arm home"]
        PLACE["PLACE: put cube beyond lane line"]

        INIT --> SURVEY --> LOOK
        LOOK -->|"dCube > 0.68 m or no cube"| CRUISE
        LOOK -->|"dCube ≤ 0.68 m"| APPROACH
        CRUISE --> LOOK
        APPROACH --> LIVE --> PICK
        PICK -->|"cube held"| PLACE
        PLACE -->|"cube placed; goals remain"| LOOK
        PLACE -->|"goal count cleared"| RESCUE
    end

    HELP["HELP event"]
    STOP["Stop wheels and arm"]
    HELP --> STOP
    STOP --> RESCUE

    subgraph RESCUE["RESCUE"]
        JUNCTION["To junction along main lane"]
        SIDE["Turn and enter side lane at 90°"]
        COW["Drive to cow; stop 0.21 m short"]
        GRAB["Grab cow; check jaw closure"]
        RETURN["Back out, turn, carry cow back"]
        ENDLINE["Move until body is 3 cm past end line"]
        PUTDOWN["Put cow down beyond end line"]
        JUNCTION --> SIDE --> COW --> GRAB --> RETURN --> ENDLINE --> PUTDOWN
    end

    PUTDOWN --> DONE["DONE: stop wheels, arm home"]
    STOP --> ABORT["ABORT: stop wheels"]
```

**Important diagram note:** This is a high-level interpretation of the slide, not a verified transcription of every code transition. In particular, the exact trigger/branching between normal completion, HELP handling, `ABORT`, and `DONE` must be confirmed from the mission implementation. The HELP-to-RESCUE arrow summarizes the mission behavior and does not replace the put-down exception described above.

## 6. Requirements to verify

The final demo presentation lists these six requirements.

| ID | Category | Requirement |
|---|---|---|
| R1 | Debris clearance | Before attempting a normal pickup, position the robot so the center of the selected block is no more than **8 cm ahead of the front bumper**. |
| R2 | Debris clearance | For each debris pickup, plan a grasp pose with the gripper fingertips at least **6 mm above the estimated floor**. |
| R3 | Debris clearance | After selecting a debris block, confirm a grasp of that **same block within 30 seconds** of selection. |
| R4 | Rescue | After the first confirmed grasp of the rescue target, do not grasp, push, or move debris blocks for the remainder of the rescue. |
| R5 | Rescue | Place the rescue target only after the **entire chassis has crossed the clearing lane's end line**. |
| R6 | Mission progress | If the robot remains stationary for **60 consecutive seconds while movement is required**, stop the wheels, log a stall, and mark the trial as failed. |

## 7. Notes for formal verification in UPPAAL

The FSM and requirements above provide the mission-level specification. Before translating them into UPPAAL, the model should distinguish:

- **Mission control:** current phase/state and HELP handling.
- **Debris interaction:** selected block identity, grasp confirmation, and whether debris manipulation is permitted.
- **Rescue target handling:** whether the cow has been grasped and whether the chassis has fully crossed the end line.
- **Motion progress:** whether movement is required and how long the robot has remained stationary.
- **Terminal outcomes:** successful completion (`DONE`) versus failure/abort (`ABORT`).

Potential verification properties, to be formalized after the implementation details are checked:

1. A normal debris pickup is not attempted unless the selected block is within the specified 8 cm positioning limit.
2. Every planned debris grasp satisfies the 6 mm floor-clearance requirement.
3. A selected block is either confirmed grasped within 30 seconds or the attempt follows a defined failure/retry/abort path.
4. After the first confirmed rescue-target grasp, no debris manipulation occurs during the remainder of rescue.
5. The rescue target is not placed until the whole chassis has crossed the end line.
6. A 60-second stationary condition while movement is required leads to the specified stall response.
7. The model has no unintended deadlocks, and terminal success/failure states are handled explicitly.

These are verification goals, not claims that the properties have already been proven.

## 8. Source and modeling status

**Source:** *Rescue and Debris Clearance Robot – Final Demo* presentation, especially the mission FSM slide and the specifications slide.

**Modeling status:** This document captures the presentation-level FSM. It is a starting specification for UPPAAL, not yet a formal model or proof. Exact guards, intermediate rescue state names, timeout behavior, retry paths, and the detailed `ABORT` conditions should be reconciled with the current mission source code before verification.

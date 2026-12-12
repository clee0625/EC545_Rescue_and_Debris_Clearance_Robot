# EC545 — MOOVERS Robot
## UPPAAL Modeling and Formal Verification Report

### 1. Project overview

MOOVERS (MObile Obstacle-clearance Vehicle for Emergency Rescue Service) is a rescue and debris-clearance robot based on the Hiwonder LanderPi. Its mission is to clear debris from a lane and respond to a HELP request by locating and carrying a rescue target (represented by a toy cow) beyond the lane's end line.

The project uses a mission finite-state machine (FSM) to coordinate debris clearance, HELP handling, and rescue behavior. The UPPAAL work models selected safety and timing requirements as smaller timed automata and checks their properties.

The project presentation identifies six requirements for formal verification: three related to debris pickup, two related to rescue behavior, and one related to mission progress.

### 2. Modeling approach

The UPPAAL work was divided into five smaller templates:

1. `HelpControl`
2. `RescuePlacement`
3. `DebrisPickup`
4. `RescueSafety`
5. `StallDetection`

Each template represents a particular part of the mission. The templates were instantiated together in the system declarations:

```cpp
H = HelpControl();
R = RescuePlacement();
D = DebrisPickup();
S = RescueSafety();
T = StallDetection();

system H, R, D, S, T;
```

This modular approach makes it easier to inspect and verify individual behaviors before checking the combined system.

### 3. Model descriptions and verification results

#### Model 1 — HelpControl

**Purpose:** Represent how a HELP request interacts with normal clearing and an ongoing put-down operation.

The model contains the locations:

- `Clearing`
- `PutDown`
- `HelpResponse`
- `Rescue`

The model represents the rule that an ongoing put-down finishes before the HELP response proceeds. It also represents the transition from HELP handling into rescue mode.

**Verified properties:**

```cpp
A[] (!rescue_on || !putdown_active)
```

Checks that rescue mode and an active put-down do not occur simultaneously.

```cpp
A[] (putdown_active imply !rescue_on)
```

Checks that an active put-down implies rescue mode has not started.

```cpp
A[] not deadlock
```

Checks that the model has no deadlocked state.

**Result:** All three queries were reported green in UPPAAL.

#### Model 2 — RescuePlacement

**Purpose:** Represent the condition that the rescue target must not be placed until the entire robot body has crossed the clearing lane's end line.

The model contains:

- `RescueTravel`
- `PastEndLine`
- `CowPlaced`

The Boolean variable `wholeBodyPastEndLine` records whether the model has reached the full-body-crossing condition.

**Verified properties:**

```cpp
A[] (R.CowPlaced imply wholeBodyPastEndLine)
```

Checks that the rescue target can only be placed when the full-body-crossing condition is true.

```cpp
A[] not deadlock
```

Checks that the model has no deadlocked state.

**Result:** Both queries were reported green.

#### Model 3 — DebrisPickup

**Purpose:** Represent the pickup constraints for normal debris blocks.

The model contains:

- `BlockSelected`
- `GraspPlanned`
- `GraspConfirmed`
- `GraspFailed`

The model uses integer millimeter measurements for the pickup geometry:

```cpp
const int MAX_BLOCK_DISTANCE_MM = 80;
const int MIN_FINGER_HEIGHT_MM = 6;

int block_distance_mm = 50;
int finger_height_mm = 10;

clock graspClock;
bool grasp_confirmed = false;
bool grasp_timeout = false;
```

The grasp-planning transition requires the selected block center to be no more than 80 mm ahead of the front bumper and the gripper fingertips to be at least 6 mm above the estimated floor. A clock represents the 30-second grasp-confirmation deadline.

**Verified properties:**

```cpp
A[] (D.GraspConfirmed imply grasp_confirmed)
```

Checks that the confirmation location corresponds to a confirmed grasp.

```cpp
A[] not deadlock
```

Checks that the model has no deadlocked state.

```cpp
A[] (D.GraspFailed imply grasp_timeout)
```

Checks that entering the failure location is accompanied by the timeout flag.

```cpp
E<> D.GraspFailed
```

Checks that a timeout/failure state is reachable.

**Result:** All four queries were reported green.

#### Model 4 — RescueSafety

**Purpose:** Represent the restriction on debris movement after the rescue target has been grasped.

The model contains:

- `RescueApproach`
- `CowGrasped`
- `RescueComplete`

The Boolean variables `cow_grasped` and `debris_moved` represent the rescue-target grasp and debris-movement status.

**Verified property:**

```cpp
A[] (cow_grasped imply !debris_moved)
```

Checks that the model never reaches a state in which the rescue target has been grasped and debris has been moved.

**Result:** The query was reported green.

#### Model 5 — StallDetection

**Purpose:** Represent detection of a prolonged stall while movement is required.

The model contains:

- `MovementRequired`
- `StallDetected`
- `TrialFailed`

A clock tracks the modeled stationary interval. The `MovementRequired` location has the invariant:

```cpp
stallClock <= 60
```

At the 60-second threshold, the transition to `StallDetected` sets the wheel-stop and stall-log flags. The next transition marks the trial as failed.

**Verified properties:**

```cpp
A[] (T.StallDetected imply (wheels_stopped && stall_logged))
```

Checks that stall detection is accompanied by the wheel-stop and logging flags.

```cpp
A[] (T.TrialFailed imply trial_failed)
```

Checks that entering the failed-trial location sets the failure flag.

```cpp
E<> T.TrialFailed
```

Checks that the failed-trial state is reachable.

**Result:** All three queries were reported green.

### 4. Combined-system verification

After instantiating all five templates, the following query was run:

```cpp
A[] not deadlock
```

**Result:** The query was reported green.

This indicates that UPPAAL found no deadlocked state in the combined abstract model under the transitions, guards, invariants, and declarations currently defined.

### 5. Summary of verification results

| Model | Number of queries | Reported result |
|---|---:|---|
| HelpControl | 3 | All green |
| RescuePlacement | 2 | All green |
| DebrisPickup | 4 | All green |
| RescueSafety | 1 | Green |
| StallDetection | 3 | All green |
| Combined system | 1 | Green |
| **Total** | **14** | **All reported green** |

### 6. Modeling assumptions and limitations

The results apply to the abstract UPPAAL models, not automatically to every behavior of the physical robot.

Important limitations include:

1. **Abstract movement:** The rescue-placement model uses a Boolean condition to represent full-body crossing. It does not calculate the chassis geometry, wheel odometry, or physical distance to the end line.

2. **Pickup measurements:** The debris-pickup model uses fixed example measurements. It does not receive live camera, depth, or robot measurements.

3. **Grasp timing:** The model represents the 30-second deadline using a clock, but does not model all possible perception, arm-motion, and retry behaviors.

4. **Debris movement during rescue:** The rescue-safety model abstracts debris movement into a Boolean variable. It does not model every obstacle-clearing action or all physical interactions during rescue.

5. **Stall detection:** The stall model represents a 60-second clock while movement is required. It does not yet model real wheel-odometry feedback or clock resets when the robot resumes movement.

6. **HELP behavior:** The HELP model captures the modeled put-down and rescue transitions, rather than every asynchronous event and control-loop detail in the ROS 2 implementation.

7. **Combined model scope:** The combined deadlock query checks the modeled state space. It does not establish that the full robot software, hardware, sensors, or environment are deadlock-free.

These limitations should be considered when interpreting the verification results or extending the models.

### 7. Conclusion

Five modular UPPAAL templates were created to represent important mission behaviors and safety requirements for the MOOVERS rescue and debris-clearance robot. The models cover HELP handling, safe rescue placement, debris-pickup constraints, debris-movement restrictions during rescue, and stall detection.

All 13 individual-model queries and the combined-system deadlock query were reported green in UPPAAL. These results provide an initial formal-verification foundation for the modeled behaviors and help identify assumptions that should be addressed in future refinements.

The next step is to strengthen the abstractions by connecting model variables to physical measurements and implementation behavior, then validate the requirements against real-robot and simulation runs.

### 8. Contribution

The UPPAAL modeling and verification work was part of the formal-methods contribution to the MOOVERS project. The project presentation identifies Anshu Behera's responsibilities as UPPAAL modeling, FSM drafts and modeling, and objective and motion planning and execution.

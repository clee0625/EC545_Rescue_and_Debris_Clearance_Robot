# Real LanderPi camera: what we measured, for the RL training

Cheongjae Lee, 2026-11-16 (Boston time). For Seunghyun's training ("replace our assumed camera noise with the real
camera's accuracy").

Everything below was measured on the real robot unless a line says *computed*, *assumed* or *suggestion*.
Sample sizes are small (six frames, one object size, one evening), so treat the numbers as first values, not a
finished noise model. Section 7 lists what is still missing.

## 1. Summary

| What training assumes | What the real robot gives | Confidence |
|---|---|---|
| Object position, updated 10 times a second | 6 to 9 times a second, with stalls of up to 0.75 s | Measured twice |
| Position noise | Jitter under 1 mm on a still cube; bias of 1 to 3 mm sideways over 6 cm, about 5 mm forward | Few frames, rough ruler |
| Object always visible | With the arm at home, NOT visible closer than about 22 cm from the robot's centre. The taught grasp spot is at about 16 cm, so from the home pose the camera cannot see the cube there. The camera rides on the arm, so what it sees during a reach depends on the arm pose; that was not measured | Measured at the home pose only |
| Object size | Height within about 1 mm; footprint 2 to 4 mm short | Three 30 mm cubes |
| Shape label | Flat top vs curved top works; cube vs cylinder is NOT reliable | Three cubes |
| Delay | Not measured | - |

The two findings that matter most for training are the update rate with stalls, and the blind zone during the grasp.
The position jitter is small enough that it should not be the main thing the policy has to survive.

## 2. Set-up

| Item | Value |
|---|---|
| Robot | Hiwonder LanderPi (mecanum), ROS 2 Humble in the `MentorPi` container |
| Camera | Aurora 930 on the arm (USB ID 3251:1930) |
| Arm pose | Home / boot pose, servo pulses 500 / 730 / 130 / 100 / 500 |
| Scene | Robot on the taped lab floor; 30 mm wooden cubes (red, blue, green) 26 to 40 cm ahead |
| Code | `SPRINT3/code/perception/estimate.py`, `estimate_once.py` (colour + depth, no learned model) |
| Saved frames | `SPRINT3/code/perception/real_frames/` (two frames); four later frames are still in the robot's container under `/home/ubuntu/perception/perception_frames/` |

## 3. Camera facts

| Property | Value | How we know |
|---|---|---|
| Colour image | `/ascamera/camera_publisher/rgb0/image`, `bgr8`, 640 x 400 | Read from the topic |
| Depth image | `/ascamera/camera_publisher/depth0/image_raw`, `mono16`, 640 x 400 | Read from the topic |
| Depth unit | Millimetres | Depth at the image centre read 0.386 m; from the camera's height and angle the floor should be at 0.384 m (*computed*) |
| Intrinsics | fx 421.5, fy 422.3, cx 317.7, cy 199.4 | `depth0/camera_info` |
| Depth frame | `depth_camera_link`, optical convention (z forward) | TF + the surface fit |
| Camera pose at home | 0.104 m forward, 0.021 m left, 0.246 m up in `base_footprint`; looking 40 degrees below horizontal | TF |
| `base_link` | 0.054 m above `base_footprint` | TF |
| Valid depth pixels | 79 to 81 % of the image | Six frames |
| Shortest depth reading | 0.25 m | Six frames. This is NOT a measured sensor limit: the nearest floor in view is about that far away anyway. The gripper jaws are closer and returned no depth, so a minimum range exists somewhere below 0.25 m. Its value is unmeasured (the training code assumes 0.15 m) |
| Depth noise on the flat floor | 0.9 to 1.1 mm (standard deviation of the residual to a fitted plane); values come in 1 mm steps | Two saved frames |
| Depth missing at object edges | About 10 % of a cube's pixels have no depth | One frame, three cubes |
| Floor vs TF | Fitted floor is tilted 1.6 to 1.8 degrees and 5 to 6 mm below z = 0 of the TF | Six frames. The estimate fits the floor per frame, so this is absorbed |

Differences from the simulation that needed code changes: the sim publishes depth as `32FC1` in metres, the real camera
as `mono16` in millimetres; and the sim depth has no noise.

## 4. Timing

| Stream | Average rate | Shortest gap | Longest gap |
|---|---|---|---|
| Colour, browser viewer open | about 6 per second | 0.054 s | 0.57 s |
| Colour, browser viewer closed | about 8 to 9 per second | 0.053 s | 0.75 s |
| Depth | about 8 to 10 per second | 0.059 s | 0.81 s |

- The shortest gaps show the camera can deliver about 19 frames a second; something stalls it regularly.
- The colour and depth frames used for one estimate were 0, 87, 0, 63 and 0 ms apart in five runs.
- Cause of the stalls: not established. The robot runs Hiwonder's full app suite at the same time (hand gesture,
  object tracking, line following, AR, lidar app, web video), so processor load is my guess. *Not checked.*
- Delay from the camera to a finished estimate: **not measured.** One estimate took a few seconds as a stand-alone
  script, but most of that is start-up, not processing.

## 5. Accuracy of the estimate (30 mm cubes)

### 5.1 Repeatability, nothing moved

| Cube | Run 1 (forward, left) cm | Run 2, about 11 min later | Change |
|---|---|---|---|
| Red | 33.44, +6.98 | 33.40, +7.02 | 0.6 mm |
| Blue | 33.75, +1.15 | 33.68, +1.17 | 0.7 mm |
| Green | 33.73, -4.60 | 33.71, -4.65 | 0.5 mm |

In a third run the red cube changed by 0.2 mm and the blue cube by 2 mm. The blue cube may have been nudged while
another cube was moved, so I do not know whether 2 mm is noise.

### 5.2 Against a ruler

| Check | Ruler | Estimate | Difference |
|---|---|---|---|
| Red to blue, centre to centre | about 60 mm | 58.6 mm | -1.4 mm |
| Blue to green, centre to centre | about 61 mm | 58.2 mm | -2.8 mm |
| Green cube moved straight back | about 60 mm | 64.6 mm | +4.6 mm |
| Cube centre height (true 15 mm) | 15 mm | 14.4 to 14.9 mm | -0.1 to -0.6 mm |

- Ruler readings were approximate ("about"), so part of each difference may be the ruler.
- Both sideways distances read short by 2 to 5 %. A possible cause is that the colour and depth images are not
  perfectly registered to each other; the code assumes they are. *Hypothesis, not checked.*
- Absolute distance from the robot was never checked with a ruler, only differences.

### 5.3 Size (true 30 x 30 x 30 mm)

| Distance from robot centre | Length | Width | Height |
|---|---|---|---|
| 26 cm (blue) | 28.5 | 27.7 | 29.4 |
| 33 to 34 cm (red, green, blue) | 28.1 to 30.9 | 26.3 to 27.6 | 28.8 to 29.7 |
| 40 cm (green) | 32.5 | 25.0 | 29.4 |

- Height is good to about 1 mm at every distance tested.
- The footprint reads 2 to 4 mm short up to 34 cm, because edge pixels have no depth. For gripping, open a few
  millimetres wider than the estimate says.
- At 40 cm the footprint is off by up to 5 mm and a false heading appears (a cube was reported as having a long axis).

### 5.4 Shape and colour

| Item | Result |
|---|---|
| Colour, and the force class taken from it | Correct for red, green and blue in every frame (red 0.5 N, yellow 1.0, green 1.5, blue 1.75; yellow not tested) |
| Flat tape on the floor (green, blue, pink) | Ignored correctly in every frame |
| Flat top vs curved top | First version called every cube a sphere: it judged flatness within 1 mm of the single highest point, which is a noise spike on real depth. Fixed; flatness score is now 0.66 to 0.69 at 34 cm and 0.80 at 26 cm (curved is below 0.50) |
| Cube vs upright cylinder | Not reliable. The outline score for real cubes is 0.82 to 0.93 and the dividing line is 0.90; the red cube flipped between runs. Reported with low confidence |
| Heading | Not meaningful for cubes; not tested on long objects |

## 6. Where the camera can see

| Zone (distance from the robot's centre, arm at home) | Result |
|---|---|
| Closer than about 22 cm | Not visible (*computed* from the camera pose; confirmed by a cube at the grasp spot showing only a sliver at the bottom edge) |
| 26 cm | Fully visible, best quality (2,500 points on the cube) |
| 33 to 34 cm | Good (1,500 to 1,750 points) |
| 40 cm | Usable for position and height; size and heading rough (1,200 points) |
| Beyond 1.5 m | Ignored by the code |

The taught grasp spot is about 16.4 cm ahead (*computed*: the cube was fully visible at 26.4 cm after being slid 10 cm
forward from the grasp spot). So with the arm held at home, the camera gives no update in the last 10 cm of an
approach. The gripper jaws are also in the bottom of the picture.

During a reach the camera moves with the arm, so this table does not describe what it sees then. Two things decide
that and neither is measured yet: the depth sensor's minimum range (see section 3), and how much of the view the jaws
and the object's closeness take away. An earlier version of this note said the sensor cannot measure closer than
0.25 m; that was not supported by the data and is corrected here.

## 7. Not measured yet

- Delay between a frame and a usable estimate.
- Anything while the base or the arm is moving.
- How much the gripper hides the object as it closes in.
- Objects other than 30 mm cubes: other sizes, spheres, cylinders, heavy or fragile items, yellow.
- Objects on a table (only seen in the camera viewer, not estimated).
- Lighting changes and glare.
- Statistics: there are six frames, so nothing here says how often the estimate is badly wrong.
- Absolute distance from the robot.

## 8. Suggestions for the training (mine, to discuss)

These are proposals based on the numbers above, not measurements.

| Training setting | Suggested starting value | Based on |
|---|---|---|
| Update rate of the object position | 6 to 9 per second, randomised | Section 4 |
| Stalls | Now and then hold the last value for 0.5 to 0.8 s | Section 4 |
| Position jitter per update | About 1 mm | Section 5.1 |
| Position bias, fixed for a whole attempt | Up to 3 to 5 mm, plus a sideways scale error of up to 5 % | Section 5.2 |
| Blind zone and field of view | Switch the existing wrist-camera visibility model on (`LP_CAM_FOV=1`). Its field of view (74 x 51 degrees) matches the real lens data (74.4 x 50.7). Its minimum range (`LP_CAM_MIN`, 0.15 m) is unverified; the real value lies somewhere below 0.25 m | Sections 3, 6 and 8a |
| Size input | Footprint 2 to 4 mm short; height within 1 mm | Section 5.3 |
| Shape input | Do not rely on cube vs cylinder | Section 5.4 |
| Delay | Unknown. Until measured, randomising something like 0.1 to 0.3 s would be a guess, and should be labelled as one | Section 7 |

### 8a. Compared with the current training settings

Read on 2026-11-16 from `users/sun1104/landerpi_task/landerpi_reach/lift_mdp.py` and the p4 evaluation job file
(read-only; nothing in that folder was changed). "p4 value" = the code default times `LP_CAM_SCALE=0.5`, or the value
set in the job file. From the code: the scale multiplies the noise, bias and size errors and also the PROBABILITY of
a missed update, an outlier and a wrong shape class; the outlier size itself is not scaled. Please correct this table
where I have read it wrong.

| Setting | p4 value | Real robot |
|---|---|---|
| Update rate (`LP_CAM_PERIOD=3` at 30 policy steps a second) | 10 per second | 6 to 9 per second |
| Position noise per update (`LP_CAM_POS`) | 1.5 mm | Under 1 mm |
| Position bias per attempt (`LP_CAM_BIAS`) | 1.5 mm | 1 to 5 mm |
| Delay (`LP_CAM_DELAY_MAX=3` steps) | 0 to 0.1 s | Not measured |
| Missed updates (`LP_CAM_DROP`) | 1.5 %, one at a time | Stalls of 0.5 to 0.8 s: several updates in a row |
| Outliers (`LP_CAM_OUT_P`, `LP_CAM_OUT`) | 0.5 % of updates, up to 20 mm | Not observed in six frames |
| Size error (`LP_CAM_SIZE`) | 1.5 mm | 2 to 4 mm short on the footprint |
| Wrong shape class (`LP_CAM_MISCLS`) | 1 % of attempts | Cube vs cylinder flipped between runs |
| Field of view (`LP_CAM_HFOV`, `LP_CAM_VFOV`) | 74 x 51 degrees | 74.4 x 50.7 degrees |
| Visibility model (`LP_CAM_FOV`) | **Off** | The real camera does lose sight of the object |
| Minimum range (`LP_CAM_MIN`) | 0.15 m (unused while the model is off) | Below 0.25 m; not measured |

Largest mismatches: the visibility model is off, stalls are not modelled as runs of missed updates, the update rate is
a little optimistic, and the shape class is far less reliable than 1 %.

Two points I would argue for:

1. **Do not train with near-perfect positions because the jitter is under 1 mm.** The bias, the stalls and the blind
   zone are the larger effects.
2. **Losing sight of the object may be the biggest gap.** p4 was trained and evaluated with the visibility model off,
   so it gets a position right up to the grasp. The real camera will not always give it that. The policy needs to
   learn to finish from its last seen position.

Questions for Seunghyun:

- Is p4 the current best model, and are the values in section 8a right?
- Was `LP_CAM_FOV=1` tried in training, and what happened?
- In which frame does the policy expect the position: `base_link` (what the estimate outputs) or something else?

Being tested now, on a copy of the p4 task in `users/clee0625/camrl` (evaluation only, his folder untouched): the p4
model under the measured camera settings, to see how much it loses before any retraining.

## 9. Next measurements planned

1. Thirty estimates in a row on a still scene, to get a proper average and spread.
2. A cube pushed along a ruler, for absolute distance and scale.
3. The delay from frame to estimate.
4. The same checks with a sphere and a cylinder, and with the cube on a table.

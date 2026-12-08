#!/usr/bin/env python3
"""
clear_lane_v12.py - EC545 mission v12 (2026-12-08, CJ + Claude: the RESCUE, in the sim first) = clear_lane_v11.py r10 +
STAGE C: after the HELP response (v9 stage B: stop, drop a held block, camera toward the cow) the robot drives to the cow.
v11 is unchanged (SY and Mingjin tune it on the robot). Arena: build_arena_v4.py (cow at its measured size, end line).
  r1 (step 2 of the plan: drive to the cow):
     (1) ROUTE (CJ: "turn 90 degrees as it enters the side lane"): along the main lane's centre until level with the
         cow's along-lane position (from the camera: the HELP look / survey, n.cow_o), turn 90 deg in place toward it,
         then the side lane is "the lane" (lane keeping, detours, clamp). Its frame starts as the main lane turned
         90 deg at that spot; a still look that sees the side lane within RESCUE_LANE_TOL replaces it, any other is
         ignored. Ends with the cow GRASP_X ahead of base_link (the grab is step 3, not built).
     (2) THE PATH: steps of at most RESCUE_STEP, a still look (boot pose) before each. Every object seen in the lane
         ahead becomes a temporary obstacle (detour box as for the bar), so drive() goes round it inside the lane.
     (3) PUSH (CJ: "push first, pick aside with 2 failed pushes"): a detour refused (no room inside the lane) ->
         push the object sideways, jaws closed and turned across the lane (wrist 500 + RETRY_TURN), fingertips
         PUSH_TIP_H above the floor, a straight IK sweep, "just enough": until the robot can pass it at the lane limit
         on the other side (+ PUSH_BEYOND), never past the tape's inner edge. Direction: the side that needs the
         shorter push and is possible. After PUSH_TRIES pushes of the same object (within RESCUE_SAME): picked up and
         put outside the lane line (handle_cube, as in the clearing). A bar (not a block) is only pushed.
     (4) HELP DROP TO THE SIDE (CJ: "drop it to the side ... dropping it in front will just create another obstacle"):
         the held block is dropped BESIDE the body (more than HALF_W + its half size + DROP_MARGIN across), on the side
         of the nearer lane line first, then the other side; v9's in-front drop only if neither side has a pose.
  r2 (sim run clear_lane_v12_2026-12-08_125045: the robot drove into blocks - CJ: "pushing objects with its body, no.
     push it aside with the arm"): frames 241-243 a block tips over at the left front while the v10 detour goes round
     another one (v10's detour handles ONE obstacle at a time, its path to the go-round point is not checked against
     the others); the first push was decided with its block already under the robot; two pushes had no IK (the base
     stopped short of the push spot) and still removed the block from the map; in the side lane the octagon was
     "gone round" on paper and driven over (far looks place objects a few cm off, never refined).
     (1) CORRIDOR instead of the v10 detour: before every step the body's path (sideways at the current spot, then
         straight along) is checked against EVERY known object + RESCUE_CLEAR; the lateral position nearest the
         wanted one that clears all of them is taken; the move itself is a plain go-to-pose (rescue_move).
     (2) No lateral position clears the next step -> the nearest object ahead is pushed; nothing moves forward
         through a known object, also one in the camera's blind zone (< ~0.25 m ahead: the map remembers it).
     (3) THE RESCUE MAP: every still look updates the objects it sees (nearest within RESCUE_SAME: newest position,
         larger size); an object RESCUE_SEEN ahead, in view and not seen, is removed. Objects are circles of half
         their diagonal (any rotation). Bars stay in n.obstacles and are checked as boxes.
     (4) PUSH PLANNED BEFORE MOVING: base along = object GRASP_X ahead (bumper PUSH_FRONT clear of it); the base
         lateral is the first (nearest the sweep's middle) with a free path there AND IK for every waypoint. The push
         direction must also have no other object in the strip the object slides through.
     (5) AFTER A PUSH the camera is aimed at the planned spot and measures the object again (NNN_push_check.npz);
         its position in the map is updated (not seen -> assumed at the planned spot). A push that did not happen
         keeps the object where it was. PUSH_TRIES pushes -> picked up and put aside (bars: stop).
  r3 (CJ: "first push didn't even touch any object"): the bar (+0.144 m across, along the left line) was picked as "the
     nearest object ahead" although the right-side blocks were what closed the corridor, and r2 aimed every push at
     the lane limit: the bar was already beyond that target, so the sweep ran from +0.108 to +0.081 m, between the
     robot and the bar, toward the lane centre, touching nothing ("left by -52 mm").
     (1) Blocked -> the lateral position with the FEWEST objects in the way (nearest the wanted one on a tie) is
         chosen, and the nearest of THOSE objects is pushed.
     (2) The push target is "just enough" for the body at THAT position (+ RESCUE_CLEAR + PUSH_BEYOND), away from it
         first, but never past the tape (then as far as it may go); a push of under 5 mm is never made.
     (3) RESCUE_CLEAR 0.03 -> 0.02 m (the bar + a block on the right left 22.3 cm; the body + 2 x 3 cm needs 23.3).
     (4) JAWS CLOSED from the start of the drive until the cow (CJ: "just leave the jaw closed until it reaches cow");
         opened only for a pick-aside and at the cow.
  r4 (CJ: "after the robot drops the object because help was called ... instead of going home, go straight to look at
     the cow"): after the HELP drop the arm goes from the drop pose straight to the camera pose toward the cow (gaze
     search from where it is; v9's turntable-only look pose if that finds none). No drop (nothing held, or the
     careful put-down in front): unchanged, home first.
     CJ's screenshot (r3 run): the green cube dropped at the HELP call (0.24 m ahead, 0.16 m to the right) was pushed by
     the right front wheel - it lay where the boot-pose camera does not see it, so the rescue map never had it:
     (a) the HELP drop must be beside the body AND not ahead of the bumper (x <= FRONT), so driving on never meets it;
     (b) the dropped block goes into the rescue map at once (position from the arm model);
     (c) an object whose circle reaches into the lane counts (r3: only a centre inside the lane).
     Run clear_lane_v12_2026-12-08_131705 (r3): both pushes slid their cubes to the right line (frames 241, 243), but
     the robot then stood still: it was at -0.020 m across (the base spot of the last sweep), and a cube pushed "just
     enough" for a body at 0.000 m was ~2 mm inside the margin of the body at -0.020 m. Every move counted as blocked,
     even the slide AWAY from it, and "PUSH not possible" did not count as a try, so it looped:
     (d) sliding sideways keeps RESCUE_CLEAR only on the side the body slides toward (moving away is never blocked);
     (e) "PUSH not possible" counts as a push try (PUSH_TRIES -> pick aside);
     (f) PUSH_BEYOND 0.015 -> 0.025 m.
  r5 (sim run clear_lane_v12_2026-12-08_133021: three pushes worked (frames 249, 252, 254), then the robot backed up and
     picked up the 61 x 40 block: frames 255-256 show the cardboard tube lying ACROSS the lane centre in front of the
     bumper; at 0.000 m across the tube AND the block were "in the way", the block only because it was a circle of
     half its diagonal (36 mm across instead of its real 20 mm, lying along the lane), and as the nearer one it was
     pushed - not possible - picked. Then a crash: the pick-aside's put-down cleared help_busy and the HELP call that
     started the rescue was raised again):
     (1) REAL EXTENT: each object keeps its long side's direction (block_find heading, odom) and its L x W from the
         newest WHOLE view; the map box is its extent along / across the lane. Circle only when the direction is not
         known. A cut-off view no longer moves a known object (its visible centre is not the object's centre).
     (2) Once the rescue starts the HELP call counts as handled (event cleared, check_help off): no second HelpCalled.
  r6 (sim run clear_lane_v12_2026-12-08_134434 + CJ's notes):
     (1) HELP DROP back to r3 (CJ: the drop "was better before"): r4's "not ahead of the bumper" lifted the block high
         (260-280 pulse moves, 0.65-0.7 s; screenshot: block held up over the robot). Beside the body again (r1), the
         dropped block stays in the rescue map (r4 (b)).
     (2) HELP LOOK ALONG THE GIVEN DIRECTION (CJ: "since we are assuming we have an angle, just look towards the cow";
         the sweep is for objects): only the bearing of the rescue target is used (sim: the arena file's marker,
         standing in for the sound direction); turntable to that bearing in the home shape, then aimed still looks
         along it at HELP_LOOK_D until the cow is seen. Not seen -> its last camera position (survey). No --target
         and never seen: v10's sweep as before.
     (3) PICK AND PLACE ASIDE ON THE SPOT (CJ: "it could have just picked up and dropped it left side and move on"):
         after PUSH_TRIES the object is picked (track_pick) and put down WITHOUT driving away: beyond the lane line on
         the side with fewer objects near it (6 / 4 cm beyond, or just beyond), sliding to that side of the band
         first if the arm does not reach; else inside the lane as far out as it reaches. Placed at the grip height +
         RELEASE_DROP (not dropped). r5 carried it to the lane edge (the clearing routine).
     (6) STRAIGHT MOVES CHECK ONLY THE NEW FLOOR (log: after the tube's pick-aside the blue cube lay beside the rear
         right wheel, 0.17 m behind base_link; 1 mm inside the margin beside the body "blocked" every forward step,
         so the robot backed 0.34 m to push a cube it had already passed, twice): forward = the strip the bumper moves
         into, back = the strip the rear moves into (+ RESCUE_CLEAR); what is beside the body cannot come closer.
     Not done: base rotation while stopped (CJ asked for it): the turntable already turns the arm +-115 deg, and
     turning the base in place does not change how far the arm reaches (its axis is 4.5 cm ahead of base_link);
     sliding to the right side of the lane band does, and (3) does that. Rotation WHILE DRIVING: next revision.
  r7 (r6 reached the cow; frames: every push moved its object as planned, nothing in view was touched; the cow was
     NOT in the last frame - 0.17 m ahead is below the camera's view - and the arena file has it ~3 cm right / 2 cm
     closer than the robot believed):
     (1) NO UNNEEDED HOME MOVES (CJ): after a push the arm goes straight to the look at the pushed object
         (aim_direct: gaze search seeded with the home shape turned toward the point, one move); before a still look
         the home pose is sent only if the arm is not there already (r6 sent it every step: 1.2 s each).
     (2) STEP 3 - THE GRAB: the base stops with the cow COW_STOP_X ahead, a CLOSE LOOK (aimed, find_cow, saved as
         NNN_cow_look.npz) gives its position and long side (cow_find: new heading_deg key), the base moves so it is
         GRASP_X ahead, jaws open, across its body (wrist_for_faces, long side), fingertips COW_TIP_H (45 mm) up, close
         (sim: GRIP_CLOSE + jaw check; real: contact close with COW_SQUEEZE), lift.
     (3) CARRY VIEW (CJ: rotate the wrist so the cow blocks the camera least): the home shape with the wrist at
         0 / +-45 / +-90 deg; the one with the least of the image closer than CARRY_NEAR (or without depth) is kept.
         While carrying, detections within CARRY_SKIP_R of the jaws are the cow; wheels and arm may move together.
     (4) THE WAY OUT: backwards out of the side lane to the junction (the map of the way in), turn back to the main
         lane's direction (its map restored), forward until the whole body is CLEAR of the end line (seen as a line
         across the lane, target_x) + 3 cm, the cow put down in front. RESCUED.
     (5) BLOCKED WHILE CARRYING (CJ): the cow down beside the robot, the blocker pushed (or picked and put aside), the
         cow grabbed again (close look), then on.
  r8 (first REAL run of v12, clear_lane_v12_2026-11-21_160435 by the Pi's clock: 8 pushes, the turn, the side lane,
     stopped at the cow - then "close look: the cow is NOT seen"; frame 040 has the cow in the middle of the image,
     find_cow measured it at (0.20, +0.13) but rejected it on colour: white 0.15 (needs 0.15; survey 0.72, close frames
     0.12-0.18). The side-lane looks after the turn were 12-14 cm off the frame used and were ignored, so the robot
     drove the side lane on a frame off-centre and stopped with the cow 11 cm to its left (odometry yaw did not
     drift: on the robot it starts at -58 deg)):
     (1) CLOSE LOOK: white share COW_CLOSE_WHITE (0.05) for this look only, and the object must lie within COW_CLOSE_R
         of the remembered cow.
     (2) SIDE LANE: the first look after the turn whose lane is within RESCUE_LANE_FIRST (15 deg, 0.20 m) re-centres
         the side-lane frame; after that RESCUE_LANE_TOL (0.08 m) as before.
  r9 (real runs 2026-12-08: the cow was seen only once, far, in the survey (white 0.21) and then 22 cm off; up close
     it reads white 0.05-0.13; frames 042-046 of run 161727 find it straight ahead with white >= 0.05 and top >= 60 mm,
     where the map had a "block 88 x 88 mm". cow_grab_test: grab, lift and put-down good; carry view tried 3 of 5 wrist
     angles, best 57 % covered. CJ: "if it has to move two, move two, then pick up"):
     (1) THE COW FINDER IN THE RESCUE: white share >= RESCUE_COW_WHITE (0.03), top >= RESCUE_COW_TOP (60 mm); the
         close look 0.03 too.
     (2) THE COW IS NEVER DEBRIS: detections within COW_MAP_R of it are not mapped (and earlier ones there removed);
         the cow put down on the floor is a circle COW_R in the map (driven round, nothing pushed into it) and is
         never pushed.
     (3) BLOCKED WHILE CARRYING: cow down, then EVERY object blocking the stretch is cleared (push / pick aside, a
         fresh look after each, at most SWAP_MAX), then the cow is grabbed again.
     (4) CARRY VIEW: a wrist angle past 0 / 1000 is made from the other end (750 pulses = 180 deg, the same grip);
         every view is saved (NNN_carry_view.npz).
  r10 (real run clear_lane_v12_2026-11-21_165353: push_check frames 028-047 have the turned, closed jaws over ~40 % of
     the image, so most checks said "NOT seen - assumed where it was pushed to"; the upright block of push 1 is at the
     same spot in 027 and 029; the robot reversed 0.34 m over a block 0.18 m behind it (rescue_push left the pushed
     object out of its path check); main-lane pushes to the right went into the side lane's opening; on the way out the
     end line was seen (061: 0.58 m, 062: 0.38 m) and reached, then frame 065 read the lavender cow in the jaws as a
     PURPLE line across 0.41 m ahead, n.end_o moved on and the robot drove ~0.5 m past the line until Ctrl+C):
     (1) PATH: the pushed object is in the path check to the push position (without the margin); the object pushed is
         the nearest on the side the robot goes (not behind it); staying at the current lateral position is a
         candidate too (no slide, so the body's own footprint is not checked).
     (2) CLOSE LOOK BEFORE THE SWEEP (blocks): at the push position the camera is aimed at the object (wrist home), the
         map entry takes the fresh position / size, the sweep is planned again from it (one more base move if the arm
         does not reach). Not seen within RESCUE_SAME: no sweep (counts as a try). A block not found for the pick-aside
         either is taken off the map.
     (3) CHECK AFTER THE SWEEP: wrist home (the jaws out of view), the camera on the middle of the old -> new path; a
         detection within PUSH_SEEN_R of that path, nearest to the OLD spot, is the object. Nothing seen: it stays at
         the old spot in the map (not assumed pushed).
     (4) END LINE: only lane-colour lines across that pass the robot's axis (END_AXIS) count (no purple: the cow); the
         first one seen is kept - a later one more than END_SAME from it is ignored.
     (5) every step of a leg is logged (straight moves too, with the end line distance on the way out).
     (6) near the side lane's opening (half a lane width + PUSH_AWAY_EXTRA of its axis, main lane) objects are pushed
         AWAY from the opening only.
  r11 (real run clear_lane_v12_2026-11-21_171915: the pick-aside of "block 42 x 24" (the yellow block) picked the red
     cube (frame 088; down look 30 x 28 x 30 mm) and took the YELLOW block off the map, so it was forgotten in the lane;
     track_pick's back-ups (frames 093, 094, 105) never looked at the rescue map; after the swap the cow lay at +0.19 m
     beside the robot, the re-grab base stays in the lane band, the arm reached ~0.16 m sideways and closed on air
     (touched 289, hold raised 22 times to 524; frame 111: the cow on its side) - and that counted as GRABBED):
     (1) PICK-ASIDE: the map entry nearest to where the block in the jaws actually was (n.last_pick_o) is the one
         removed; the one asked for stays if a different block was picked.
     (2) BACK-UPS IN THE RESCUE: track_pick backs up only if the rescue map is clear behind; a block lost because the
         back-up was refused stays in the map (the second time: the rescue stops instead of driving into it).
     (3) COW GRAB CHECK (real robot): held only if the jaw servo stopped at or below COW_GP_MAX (cow body ~256);
         otherwise jaws open, lifted, and one more try with a new close look (COW_GRAB_TRIES).
     (4) COW DOWN FOR A SWAP: the base first slides to the far side of the lane band (if free), the cow goes down
         COW_SIDE from the base centre on the other side - inside the lane, where the re-grab needs little sideways reach.
  r12 (real run clear_lane_v12_2026-11-21_174120: RESCUED, but the block picked aside right after the turn into the side
     lane went down "beyond the lane line" at -0.36 m along the side lane - that is INSIDE the main lane at the junction -
     and was not kept in the map (beyond a line); turning back restored the main lane's old map, so the way out drove
     through it):
     (1) a block put aside always stays in the rescue map (odometry), wherever it lies;
     (2) turning back to the main lane: the side-lane map's objects that lie in the main lane join the main lane's map;
     (3) in the side lane (n.main_frame), a place-aside spot or a push target inside the main lane is not used.
  r13 (CJ: "it should keep track of the map of the entire block ... add it to the map as it goes and remember it. map
     the whole scenario"): ONE WHOLE-ARENA MAP (n.rescue_map, odometry) for the whole mission instead of per-lane maps:
     (1) FED BY EVERY STILL LOOK from the start: survey, the clearing's LOOKs, HELP, every rescue step, close looks and
         push checks - any lane or none (no lane filter when stored; a lane only decides what is in the way of a move).
         The clearing's picks take their block off the map, its put-downs (the piles) go on it; the HELP drop too.
     (2) SAME OBJECT = within RESCUE_SAME and a compatible COLOUR (new: the median colour of the detection's centre in
         the colour image; two coloured readings whose hues differ by more than COL_HUE_DIFF are different objects).
         Position / size / direction are taken only from a reading not more than WORLD_FAR farther than the one the
         object has (a far look does not overwrite a close look).
     (3) REMOVED ONLY ON EVIDENCE: in view (RESCUE_SEEN, MEM_FOV_K), not hidden behind a nearer detection, not seen in
         WORLD_MISSES looks in a row; never while carrying (the cow covers the view).
     (4) no side-lane filter at the turn and no main-lane map swap at the turn back (r12 (2) is not needed any more).
     (5) a top-down picture of the map (map_NNN_kKKK.png in the run folder): objects in their colour with their number
         of pushes, the robot's outline, the lane(s), the cow, the end line - after the survey, every LOOK and every
         rescue step.
  r14 (real run clear_lane_v12_2026-11-21_175916, lanes now ~45 cm wide (measured 0.46-0.47): the turn into the side
     lane was made where the cow's FAR estimate (1.16 m, HELP sweep) put the junction; frames 053-055 show the main
     lane's line ~0.2 m ahead with the side lane's edge to the left - the side lane was 0.213 m off the frame, just over
     the 0.20 m allowed for the first look, so it was ignored; at the junction every put-down spot was inside the main
     lane (r12 (3)), so the block stayed in the jaws and the rescue stopped):
     (1) FIND THE SIDE LANE after the turn: still looks aimed SIDE_LOOK_X ahead at lateral 0 / +SIDE_LOOK_L /
         -SIDE_LOOK_L; the first that sees both lines re-centres the frame (RESCUE_LANE_FIRST now 0.35 m), then the base
         slides sideways to the side lane's centre (if the path is clear).
     (2) THE LANE WIDTH IS LEARNED: every look that sees both lines adds its width; the width assumed for one-line looks
         (lane_detect LANE_W_NOM, 0.40 m) becomes the median of them.
     (3) PLACE-ASIDE in the side lane: spots outside the main lane first; none -> a spot in the main lane as the last
         resort (it stays in the whole-arena map, so the way back knows it).
  r15 (real run clear_lane_v12_2026-11-21_180945: RESCUED path up to the way out; then a "bar" 185 x 10 mm logged in the
     clearing at the END LINE (projected into frames 024/025/087-092 it sits on the yellow end line - a tape / depth
     artefact) blocked the way out: the cow went down and the bar was "pushed" 6 times (PUSH 6 of 2), every check
     seeing nothing; the side-lane looks after the turn (frames 060-062) saw both lines with the cow between them, but
     lane_detect paired a tan floor patch (yellow, 26 deg) with the left line -> width 0.17 m, rejected):
     (1) A BAR is looked at up close (wrist home) from the push position before the sweep; nothing within 50 mm of it
         -> forgotten (a tape or a depth artefact), no sweep. In the cow swap a bar is never pushed more than
         PUSH_TRIES times (stop instead).
     (2) LANE FROM THE LINES (rescue looks, when lane_detect rejected the look): the nearest yellow lines ALONG the
         heading (|angle| <= PAIR_DEG) left and right whose distance is a plausible lane width give the lane.
  r16 (real run clear_lane_v12_2026-11-21_182533, clearing: the red cube was 0.18 m ahead with the base 22 mm from the pick
     spot (frame 034); the next aimed look missed it (too close), the WIDE look from the boot pose cannot see that close
     and matched the grey object 0.26 m further on (within WIDE_GATE 0.30) - the robot then drove toward that one and
     over the red cube (frame 036: the red cube 3 cm ahead of base_link)):
     (1) in track_pick, when the estimate is closer than NEAR_X, the wide look's gate is WIDE_GATE_NEAR (0.08 m): a match
         farther away is another object; nothing within it -> the existing back-up to see the cube again.
  r17 (CJ: "when it forgets and tries rescan, scan from around the robot to far side ... it's gonna forget what's right
     in front of it or next to it"): the RESCAN is several still looks - the floor beside the robot on the left, in
     front (left, middle, right), beside it on the right (RESCAN_NEAR, camera aimed down, wrist home), then the survey
     pose for the far side. The detections of all looks are merged (RESCAN_GATE, the nearest view kept); an entry
     counts as "not there" only if it lies inside one of the frames and no look saw it. Rescan detections also go into
     the whole-arena map.
  r18 (real run clear_lane_v12_2026-11-21_183420: RESCUED, but "12 cleared" = 10 blocks + 2 picked TWICE - put-downs 3 and 9
     (both ~0.34 m from the lane centre, 0.10 m outside the line) came back as new memory objects 24 and 35 from r17's
     rescan looks beside the robot (a "done" entry is never matched), and they counted as "in the lane" because a look
     with a wrong pair of lines (width 0.3785 m, the lane is ~0.465 m) had moved the lane frame; 23 "gone" from
     duplicates (MEM_MERGE 30 mm)):
     (1) PILES STAY PILES: a detection within PILE_SKIP of a spot where the clearing put a block down (placed_o, as
         n.placed_o) never goes into the memory (still looks and rescans).
     (2) MEM_MERGE 30 -> 70 mm (wider than MEM_SEEN 60 mm: one block seen from two distances stays one entry).
     (3) LANE WIDTH: accepted widths 0.30-0.60 m (lane_detect: 0.30-0.50); before HELP a two-line look whose width is
         more than LANE_W_DEV from the learned width (median, >= 3 looks) is rejected (the side lane, ~0.40 m, is
         after HELP and not affected).
Below: the v11 description.

clear_lane_v11.py - EC545 mission v11 (2026-12-07, CJ: "v11") = SY's clear_lane_v10_sy3.py, unchanged in behaviour
(repo main 45eef58: sy_work/patches/clear_lane_v10_sy3.py, md5 55803d538a96 = the copy run on the robot on Dec 5).
sy3 = v10 r15 + SY's edits, each marked "SY" in the code (see sy_work/README.md and sy_work/notes/findings_2026-12-05.md):
  sy:  DROP_OUT 0.045 -> 0.080 (blocks landed ON the tape), --drop-out M
  sy2: fix of the r7 crash ('%.0f' % None after a no-touch re-grip), square rule (SQUARE_TOL 8 mm), no-touch re-grip ->
       back to LOOK once, --square-tol, --wide-mm
  sy3: object memory in odometry, one retry per failed object with a camera look first, drive back to an object left
       behind, DONE only when nothing is pending, a detour that would take the body outside the lane is refused,
       --no-memory
  v11 itself only renames the logs (clear_lane_v11_<time>.csv, rec_v11_<time>/) and the start line.
  The bar must lie ALONG the lane near one line (bar centre 9.6-16.2 cm from the lane centre at a 0.37 m lane), or the
  detour is refused and the mission stops (lane_limit 0.051 m, OBST_MARGIN 0.04 m, HALF_W 0.0867 m).
  r1 (2026-12-07, sim run clear_lane_v11_175339 against arena_truth_v3.json, CJ: "start with 1 and 2"):
     (1) SIM: the jaws found EMPTY after the lift (arm home) or during the carry = the grab FAILED: gripper open, back to
         LOOK, the object gets its one retry (kind "dropped": wrist and position re-found by the camera). Before, this
         was log only and the object was marked placed; grab 1 fell back into the lane, the robot later pushed it into
         dark_wood_2 and grab 3 closed on nothing. The real robot is unchanged (its servo reading cannot tell, see v5 r4).
     (2) The grip DIRECTION and the long/short call come only from a live look that saw the block WHOLE (not cut off
         at the view's edge). Grab 1's only live look was cut off: 36 mm across looked like the long side, the jaws
         closed along the real 50 mm side and one jaw came down on top. At the pick spot with no whole view yet: back
         up BACKUP_STEP once and look again; still none -> the longest cut-off view, as before (logged).
  r2 (2026-12-07, sim run clear_lane_v11_182137, CJ: "remembering what object looked like when it was inside the full
     frame"): (1) while driving in, the vision thread's WHOLE views of the block (not cut off) are remembered, the last
     TRACK_WHOLE_N; at the pick, the grip direction comes from a whole live look, else the longest of those remembered
     approach views, and only with neither the r1 back-up runs. Offline on run 175339's approach frames (stride 2):
     dark_wood_4 whole down to 0.25 m ahead, heading 8.3 deg (truth 8.3), 50 x 36 mm (truth 50 x 36).
     (2) HELP: the still look toward the rescue target is saved (NNN_help.npz) and the log gives the cow's position in it.
     (3) One folder per run (CJ: "code name_version_date_time"): runs/clear_lane_v11_<YYYY-MM-DD>_<HHMMSS>/ holds the
         log (same name + .csv), snapshots.csv + the npz frames, and in the sim a copy of the --truth arena file.
  r3 (2026-12-07, sim runs 182137 + 230224: the put-down slide pushed the bar; the log said the bar was 91 mm):
     Why 91 mm: the vision thread uses every 2nd pixel (VISION_STRIDE 2). Looking ALONG the bar from 0.75-0.9 m, its
     depth samples lie 9-13 mm apart along it (camera 0.27 m up, f 449 px), more than block_find's 8 mm grouping cell,
     so it split into pieces and only the largest counted (28-103 mm frame to frame). The same frames at full
     resolution: 114-115 mm (true 115). The stored length then grew to ~115 silently; only the log kept "91 x 20".
     (1) BAR CHECK (CJ: "look at that first and remember it", "full resolution"): before the approach to an object
         within BAR_NEAR of a remembered bar not checked yet: camera aimed at the bar's middle, one still look, block_find
         on that frame at FULL resolution; a whole (not cut-off) view replaces the bar's length, ends and direction.
         Saved as NNN_bar_check.npz. One check per bar.
     (2) The log says when a bar's stored size grows (5 mm or more), and its label follows; after a check, the
         half-resolution readings no longer change it.
     (3) PUT-DOWN (CJ: "it should back up then put it down"): before the sideways slide, the robot centre's box around
         each bar (bar + robot outline + OBST_MARGIN, as the detour uses) is tested at the slide spot and along the
         slide. If it is hit, the put-down moves along the lane to just behind OR just ahead of the box, whichever is
         nearer (CJ agreed 2026-12-07: "always back up" would have put run 230224's 4th block 0.38 m back, on the 3rd),
         skipping drop spots within PLACE_SPACING (along the lane, same side) of an earlier put-down, and going ahead
         only if no remembered open object lies in the body's way. The base drives there first (same lateral), then
         slides. Nothing within BAR_BACK_MAX either way -> put down where it was, logged.
  r4 (2026-12-07, sim run 233006: the cardboard tube pressed into the gripper and lifted the robot's front; the approach
     to the object next to the bar drove through the bar. CJ: "implement all 4"):
     (1) GRIP DEPTH from the object's height. The jaws (robot model, geometries.usd): 32 mm from the fingertip to the
         guide rod between them, the last ~6 mm of the tip chamfered back. Old rule: tips 8 mm below the centre, at least
         12 mm above the floor -> the 49 mm tube had 32.5 mm between the jaws and pressed the rod. Now: tips at least
         GRASP_TIP_MIN (12 -> 6 mm) above the floor and at most GRIP_DEPTH_MAX (24 mm, 8 mm kept to the rod) below the
         top. Tube: tips 25 mm up; dark wood (25 mm): 6 mm up, 13 mm of flat jaw on it (was 7).
     (2) STRAIGHT-DOWN LOOK (CJ's idea) at the pick spot before the arm goes down: the camera straight above the object
         (DOWN_POSES: joints 2-4 per distance from the turntable axis, searched offline in gaze.py's calibrated model:
         camera within 0.3-7.5 deg of vertical, object within 1 deg of the image centre (4 deg at 0.20 m), 11-15 cm
         above its top), one still look, block_find at full resolution. A whole view gives the position, the height
         (top face vs the floor in the same frame) and the grip direction, and goes first. Not found / cut off / out of
         the table's reach -> the earlier estimates, logged. Saved as NNN_down.npz.
     (3) NEXT TO A BAR: the pick spot is moved sideways out of the bar's box (bar + robot outline + BAR_SIDE_MARGIN);
         the arm reaches sideways. A goal inside the bar's detour box no longer means "straight": if the straight path
         would enter the tighter box, the robot slides to the goal's lateral first, then drives along the lane.
     (4) SIM BLOCKED ARM: in the sim the joint angles (joint_states, after 0.3 s) stand in for the real servo
         read-back in the existing blocked-arm check (servo 2 held up >= BLOCK_D2 / servo 4 below >= BLOCK_D4 -> lift,
         no close, back to LOOK), and every grasp logs commanded / sim / difference. A pose the arm REACHES by lifting
         the robot (the tube case) does not show in the joint angles: (1) is what prevents that.
  r5 (2026-12-08, sim run clear_lane_v11_2026-12-08_000028: the 1st grab hit the floor; the robot then sat in a
     refused detour beside a second "bar" that was its own front):
     (1) The straight-down look took a normal still look, which also registers obstacles, changes the survey count
         and stores the lane. Frame 237_down showed the robot's front bumper at the bottom of the view; block_find saw
         it as 114 x 23 x 42 mm at x 0.107 m (the front is at 0.109) -> registered as a bar where the robot stood. Now the
         look takes its frame directly (no lane / obstacle / memory / cow side effects) and ignores detections inside
         the robot's outline. Its measurement of the block was exact: 47 x 28 x 25 mm at (0.161, -0.014); truth
         47 x 28 x 25 at (0.1606, -0.0143).
     (2) Obstacle registration (every look) ignores detections inside the robot's outline (+ BODY_SELF_MARGIN).
     (3) TIP_Z_CORR: Hiwonder's DH model (the IK; transform.py) puts the tool point 4.0-4.5 mm ABOVE the fingertips
         of the robot model (URDF joints of physics.usda + the jaw meshes), at all 6 grasp poses of run 233006. The
         sim arm tracks its commands within 1-3 pulses (run 000028: sim - commanded [-1, 1, -3, -2, 0]), so the 6 mm
         floor clearance was really ~2 mm. Every IK target is now raised TIP_Z_CORR (also the put-downs). The real
         arm is built like the URDF, so this applies there too; J2_OFFSET (servo 2 sag) is a separate correction.
  r6 (2026-12-08, sim run 000950: 7/7 cleared; CJ: the octagon went "too far in", the lying tube (6th) was "perfect"
     - both 24 mm in): corrected jaw numbers from the sim's COLLISION shapes (convex hulls of the robot model's
     meshes): the gripper bracket reaches between the jaws 29 mm above the fingertips (guide rod 30 mm; r4's "32 mm"
     came from the visible mesh only); the last ~6 mm of the tip is chamfered.
     ROUND vs FLAT top (CJ: "dividing rounded objects vs flat"), from the straight-down look's depth: the top's height
     across the object's short side, 8 bins (90th percentile each), outer 2+2 bins / middle 2. Run 000950: all six
     flat-topped objects 1.00 (25 25 25 25 25 25 25 25 mm ...), the lying tube 0.87 (40 44 48 48 48 48 44 40 mm).
     ROUND_RATIO 0.93 between them.
       flat  (or no straight-down look): fingertips GRIP_DEPTH_MAX 24 -> 18 mm below the top (CJ: "try 18 mm ... move
             to 15" if still too deep): 12 mm of flat jaw on it, 11 mm free below the bracket.
       round: fingertips ROUND_BELOW under its middle (the widest line), at most GRIP_DEPTH_ROUND (24 mm, 5 mm free
             below the bracket) below the top -> the 49 mm tube keeps run 000950's grip (tips 24 mm up).
  r7 (2026-12-08, CJ found it in the GUI: "the colliders don't follow the chamfer"): the robot model's jaw and gripper-
     bracket colliders were ONE convex hull each, which bridged the finger's step / chamfer and the gap between the
     bracket's arms. Now convexDecomposition (robots/.../payloads/instances.usda: left_jaw_link_1, right_jaw_link_1,
     gripper_link_1). With it the sim jaw readings came out 4.7-4.8 mm under the true widths in all 7 grabs of run
     004619 (23.2 vs 28, 27.2 vs 32, 40.3 vs 45, 25.2 vs 30, 25.2 vs 30, 44.3 vs 49, 31.3 vs 36 mm): the hulls had
     padded each jaw face by ~2.4 mm. JAW_OPEN_GAP 0.049 -> 0.05375 so the sim widths read true again (the "something
     held" test compares two readings of the same formula and is unchanged). Sim only.
  r8 (2026-12-08, first real run of v11, clear_lane_v11_2026-11-21_121311 by the Pi's clock: the yellow block was
     between the jaws but "NO contact up to 450 ... real 448"; CJ: "gripper closing should be much faster"; the new
     80/20 bar reads 196-199 mm):
     (1) CONTACT_LIMIT 450 -> 560. By the 11/16 calibration (385 = 30 mm, 5.6 pulses/mm) 450 still leaves the jaws
         ~18.4 mm apart, and the straight-down look measured that object 17 mm across: the jaws could not reach it.
         560 is ~0 mm (inside the 200-700 gripper range). The limit only matters while nothing is touched: the hold
         stays first touch + CONTACT_SQUEEZE, raised by the press check only until the jaws press.
     (2) FAST PRE-CLOSE to the straight-down look's width + PRE_MARGIN (first close of a grab only): one move to
         CONTACT_REF + (30 - width_mm - PRE_MARGIN) x CONTACT_PER_MM (never below CONTACT_PRE), then the fine steps.
         30 mm block: 275 -> 357 in one move, ~3 steps after. A wider object than measured stops the jaws in that move;
         that case was already detected after the pre-close. No straight-down width (or a re-grip) -> CONTACT_PRE.
     (3) CONTACT_STEP 12 -> 16 pulses, CONTACT_DT 0.15 -> 0.10 s.
     (4) OBST_SIZE_MAX 0.20 -> 0.30 m: the 80/20 piece (~197 x 25 mm from CJ's photo next to the 3 cm cube) read
         196-199 mm, right at the old cut-off, above which a detection is dropped unseen.
  r9 (2026-12-08, real run clear_lane_v11_2026-11-21_122159: the survey registered a "bar" 121 x 19 mm in the middle of
     the lane besides the real 80/20 (192 x 25 mm); its full-resolution check found nothing but kept it; at put-down 4
     the robot backed up for it, the slide's detour was refused and the robot waited until Ctrl+C; the straight-down
     look found nothing on both 30-31 mm cubes):
     (1) A bar the full-resolution check does NOT find (valid frame, camera aimed at it) is forgotten (logged). If it
         had taken one block off the survey count, the count gets it back.
     (2) DETOUR REFUSED DURING THE PUT-DOWN SLIDE: the slide stops and the block is put down from where the robot is,
         at the arm's usual reach (so it lands as much nearer the line as the slide fell short; logged). Before: the
         slide loop kept asking for 240 s.
     (3) STRAIGHT-DOWN LOOK HIGHER. In frames 014 / 026 the cube is in the colour image but the depth image has NO
         values on it (closest valid pixel 156 / 171 mm; the floor at 179 mm, the cube top at ~148 mm); the 27 mm block
         (008, top ~152 mm) was measured with a ring of missing depth. So the real depth camera returns nothing closer
         than ~15 cm (measured from these frames, not a spec sheet); the sim has no such limit. The r4 poses put the
         camera 18 cm above the floor (gaze.py model: 0.179 m at r 0.13, as measured). Straight down (<= 4 deg) the
         arm cannot go higher than ~0.19 m (servo 4 at its 42 limit), so the poses now allow up to 15 deg of tilt
         (the camera looks slightly forward): 0.20-0.21 m above the floor at 0.11-0.20 m from the turntable axis ->
         the top of a 31 mm cube ~0.18 m away, a 50 mm top ~0.16 m. No object found + no depth on the colour image's
         spot -> logged as "too close for the depth camera".
     (4) The survey look is saved (NNN_survey.npz).
  r10 (2026-12-08, real run clear_lane_v11_2026-11-21_123944 - by mistake still r8 on the Pi; CJ moved the yellow block
     after its failed grabs and took the green cube out and put it back: the memory got confused, 17 entries "gone"
     for ~9 objects, 3 objects "not found" at remembered spots 0.13-0.15 m ahead of base_link, the green cube ignored):
     (1) RESCAN (CJ: "if the cube number with the camera doesn't match with memory, do a re scan"; not a plain count
         compare - a still look never shows every remembered object - but on the signs of a confused memory): an
         object skipped as "not found", or RESCAN_GONE+ objects marked gone in one still look -> one look from the
         survey pose turned straight ahead (RESCAN_POSE), saved as NNN_rescan.npz. Every remembered open / gone entry
         takes the nearest new detection within RESCAN_GATE (8 cm: the camera-first looks found objects 11-79 mm
         from their remembered spots, MEM_MERGE is 3 cm, hence the duplicates); a pending entry with none, whose
         spot lies in that frame within RESCAN_CLEAR_R, -> gone; a detection left over -> new pending entry. At most
         one rescan between two put-downs.
     (2) A rescan brings back an object skipped as "NOT FOUND" when it sees it (once per object): the green cube put
         back was inside the skip gate (MEM_SKIP_GATE 6 cm) of its skipped entry and was ignored for the rest of the
         run. A "BLOCKED" (or other) skip stays skipped.
     (3) DOWN LOOK SANITY CHECK: frame 010 (yellow block, 47 x 17 x 27 mm, old r4 pose) had depth only on a 17 x 12 mm
         patch of the block's top (the rest beyond the camera's near limit); block_find measured that patch, the
         grab spot moved 20 mm and the jaws came down on the block (BLOCKED, twice). A straight-down measurement
         shorter than DOWN_MIN_SHARE (60 %) of the longest whole approach view is ignored (earlier estimates kept).

Below: the v10 description (r1-r15), unchanged.

clear_lane_v10.py - EC545 mission v10 (CJ 2026-12-05, for the 2026-12-09 rescue demo) = v9 r5 + OBSTACLES: the
aluminium bar is not picked, the robot goes around it. v9 is unchanged (real robot 2026-12-05: a wooden block gripped,
carried and placed; the first grab tried the aluminium bar, 21 mm wide, and the jaws stopped at 420 without touching it).
NOT RUN YET (sim or real).
  VERSION v10 (CJ: "treat bar as obstacle, should go around"):
  1. WHAT IS AN OBSTACLE (choices, see the constants): a detection OBST_LEN (9 cm) or longer AND at most OBST_MAX_W
     (3.5 cm) wide whose centre lies in the lane (the bar is ~115 x 21 mm, the longest wooden block ~62 mm, the
     cardboard tube lying ~76 mm). (r1 also had a backup rule for grabs that found nothing: removed in r2.)
     From far away the bar looked only 60 mm long (few depth points), so the length rule usually fires on a nearer
     look. block_find's size limit is raised to OBST_SIZE_MAX here, or a 12+ cm reading would be dropped unseen.
     An obstacle is kept in odometry as a segment (its long side) with half its width as radius. Detections on it
     are no longer debris (not targeted, not counted); a survey count that included it goes down by one.
  2. GOING AROUND: every base motion (cruise along the lane, the approach to a block, the carry back to the pile,
     the go-to steps) asks detour_goal() first. If the straight path of the robot's centre would bring its body
     (measured outline + OBST_MARGIN) onto an obstacle, the robot first slides sideways (mecanum) to the side that
     needs less sliding - the side inside the lane if only one of them is - then drives past, then goes on to its
     goal. It may leave the lane for this (CJ, 2026-12-05: "the robot may go outside the lane to go around").
     The robot keeps its heading along the lane throughout. The arm is not checked against the obstacle (it moves
     high: the carry poses keep the fingertips 0.15+ m up; the bar is ~19 mm tall).
  r2 (2026-12-05, first real run of v10, clear_lane_v10_081605): the survey made 5 obstacles out of one bar - three
     were SQUARE (93-126 mm on a side: blocks standing close together, merged by block_find, or a poor far view),
     which v9 had dropped as "too large" (> 12 cm) and the raised size limit let through. And the backup rule turned
     a real block into an obstacle after a grab that came down on its top (the camera said 21 mm wide; it reads widths
     low: 18 mm for a ~40 mm block that morning). Now: an obstacle must be LONG and NARROW (>= OBST_LEN, <= OBST_MAX_W;
     the bar read 111 x 23 and 100 x 18 mm); anything else over V9_SIZE_MAX is dropped as v9 did; the backup rule is
     gone (a grab that finds nothing goes back to LOOK, as in v9).
  r3 (2026-12-05, CJ after clear_lane_v10_082208: "gripper is not closing enough, and it should grip faster"):
     in every real grab so far the gripper later read only 1-2 pulses below its hold command (330 -> 328, 392 -> 391,
     344 -> 342): the servo reached its target, so the jaws were NOT pressing on the block (a pressing servo stalls
     short of its target). The contact reading (servo 8 pulses behind its step) fired before the jaws really
     pressed. And the close took 8 pulses per 0.35 s from 201: 3-6 s.
     close_to_contact() now: (1) one fast move to CONTACT_PRE (jaws ~49 mm apart by the 11/16 calibration of
     ~5.6 pulses per mm: the widest object that fits, the 49 mm tube, just touches there); (2) steps of CONTACT_STEP
     every CONTACT_DT until the reading lags CONTACT_LAG behind (contact); (3) PRESS CHECK: hold = contact +
     CONTACT_SQUEEZE, then raised by PRESS_STEP until the servo stays PRESS_LAG or more below its command (= it is
     pressing), never past CONTACT_LIMIT. No press by CONTACT_LIMIT = nothing really in the jaws (as "no contact").
     The put-down log now compares the reading with the real hold command (it compared with 410).
  r4 (2026-12-05, real run clear_lane_v10_082701: the 2nd grab came down ON a wooden block and pushed on it until CJ
     pulled the robot): its last still look (rec 030_live) saw only the far half of the block - the near half was
     below the image - so the block looked wider than long, its "long side" came out 90 deg off, the jaws were turned
     to close across its length (wider than the opening) and landed on top (servo 4 24 pulses short). Three changes:
     (1) BLOCKED ARM: right after the arm comes down, servos 2 and 4 are compared with their command; BLOCK_D2 /
         BLOCK_D4 or more off = the arm stands on something: lift at once, no close, back to LOOK. (7 real grabs on
         2026-12-05: the 4 good ones were off by <= 1 / <= 12, the 3 that landed on something by 9-22 / 12-24.)
     (2) The block's direction (and size, for the row) comes from the still look that saw it LONGEST (the least cut
         off), not from the last one.
     (3) WIDTH AT CONTACT: a long block gripped across its narrow side cannot touch wider than WIDE_MM; if it does
         (contact pulse -> mm: 11/16 calibration, CONTACT_REF at 30 mm, CONTACT_PER_MM), open, lift, wrist 90 deg
         round, down and close once more. Wide again = back to LOOK.
  r5 (2026-12-05, real run clear_lane_v10_083724, CJ: the jaws never touched the block, the grip was too light, the
     arm pushed down on the floor): the log said "touched at 326" and "pressing at 388 (13 below)", then 399 vs 401
     at the pile - the servo had simply not ARRIVED when it was read, and the lag was taken for the block.
     (1) SETTLED READS: a touch / a press now counts only if the servo has stopped moving (two readings SETTLE_GAP
         apart within SETTLE_TOL pulses) and is still that far below its command. PRESS_LAG 12 -> 20 (firmer).
         CONTACT_LIMIT 420 -> 450: the jaws still had not touched this block at 401 (the 11/16 pulse-to-mm
         calibration is off for it, or it is narrower); closing empty costs nothing, and the force stays capped by
         the press rule (team range 200-700).
     (2) FLOOR CLEARANCE AT THE GRAB: the fingertips aim at least GRASP_TIP_MIN above the floor (they aimed 8 mm
         below the block centre: 4-7 mm above the floor for these blocks, less with the arm's sag).
     (3) RELEASE HIGHER: the block is let go RELEASE_DROP above the height it was gripped at (it falls that far).
         (No servo check at the put-down: reading the five servos would make a push last longer; the jaws open
         0.45 s after the move anyway.)
  r6 (2026-12-05, real run clear_lane_v10_084656): the blocked-arm check stopped a good grab on servo 2 = -10 (the
     arm sagging a little LOWER than commanded). Every grab that landed on something was held UP: servo 2 +9..+22,
     servo 4 -12..-24; the good ones: servo 2 -10..+1, servo 4 -12..-4. Now one-directional: blocked if servo 2 is
     BLOCK_D2 or more ABOVE its command, or servo 4 BLOCK_D4 or more BELOW it.
  r7 (2026-12-05, CJ): (1) "for rectangular objects ... the shorter side": the jaws, not the camera, decide - the width
     at the first touch is checked on EVERY grip (r4: only when the camera called the block long, and its sizes read
     small); wider than WIDE_MM -> open, lift, wrist 90 deg, grip again; the narrower of the two is kept, and two
     about equal touches (SAME_MM: round / square) keep the second grip instead of giving up (wrist_step()).
     (2) --squeeze N (CJ): gripper pulses past the first touch for the hold (default CONTACT_SQUEEZE 25, 10..SQUEEZE_MAX 45).
  r8 (2026-12-05, CJ: "find the cow and locate the victim"; survey 09:21 counted 13 = 12 blocks + the cow as a block):
     cow_find.find_cow (perception/cow_find.py, tuned on 18 real frames) runs on the survey look (up to SURVEY_RANGE)
     and every still look (see_cow). The cow is remembered in odometry (n.cow_o) and logged ([COW]); detections within
     COW_CLEAR of it are not debris (not counted, not picked, not a "bar": filtered before sort_obstacles). HELP: the
     camera turns to the remembered cow; never seen -> survey pose, turntable through COW_SWEEP, a still look at each.
     HELP by keyboard (type help + Enter); the voice listener only with --voice (CJ: keyboard for now). Not run yet.
  r9 (2026-12-05, real run 09:32: the carry hunted back and forth across the left line for 15 s, ending 5 cm past its
     spot; the wheel floor V_MIN_TRACK 0.08 m/s overshoots the 1.5 cm window PLACE_TOL): in the carry, once within
     PASS_NEAR the base stops as soon as the distance grows by PASS_GROW (it went past) and puts the block down there;
     the camera thread pauses within CARRY_QUIET of the spot so the wheel loop is not slowed by it (a guess, not measured).
  r10 (2026-12-05, real run 09:38: 2nd carry ABORTED "no IK for the place", block held): (1) the carry's still look for
     the pile (v8) also re-stored the lane from a camera turned 89 deg back, and the drop spot - kept in lane
     coordinates - jumped in odometry; the lane is now put back after that look. (2) the r9 pass rule read that goal
     jump (34 -> 177 mm) as "went past" and stopped 17.7 cm short; it now restarts when the goal moves > GOAL_MOVED.
  r11 (2026-12-05, real run 09:42, CJ: the block was gripped by its far half; lowered beside the robot, the near half hit
     the left wheel): a live look whose block touches where the valid depth ends (block_find 'edge': the image bottom,
     the jaws, the sides) sees only part of it, so its centre moves away from the robot (08:27 snapshot: near half below
     the image). Such a look no longer moves the estimate: the last whole view is kept (odometry carries it). Logged.
  r12 (2026-12-05, CJ: "scrap gathering debris at one place. just move it aside outside the line like the baseline"):
     GATHER = False: each block is put down DROP_OUT beyond the NEARER line (DROP_SIDE 0, as v5b), beside where it was
     picked; the base only slides sideways to the lane edge. The pile code (gather spot, camera-found pile) is kept
     but off. Not checked: a block put down on one placed earlier at the same spot (v5b's CLEAR_R spacing is not used).
  r13 (2026-12-05, CJ: "it still goes down too much. just give an offset for a motor"): servo 2 read 7-8 pulses below its
     command at every grasp pose (09:54), i.e. the fingertips 4-5 mm lower than the 12 mm floor clearance asked for
     (gaze.py model). J2_OFFSET (+8, --j2-offset N) is added to servo 2 at the grasp pose on the real robot (the servo
     still sags ~8 below the new command, so it ends where it was asked to). The blocked check compares servo 2 with
     the command WITHOUT the offset, so it is as sensitive as before (09:49's landing on a block: +17).
  r14 (2026-12-05, CJ: blocks put down on the left were not completely out of the lane; "just make the robot use its
     wheels to shift left or right"): at the put-down the base slides PLACE_SHIFT (2.5 cm, --place-shift) further
     toward the line than lane_limit (clamp lim_extra) and the drop spot moves out by the same, so the arm's reach is
     unchanged: drop 7 cm beyond the line centre, the body's side 1 cm inside the tape. (Why: the wrist is straight at
     the put-down, so a long block lies ACROSS the line and its inner end was only ~1-2 mm past the tape.)
  r15 (2026-12-05, offline on rec_v10_095934, CJ: "make r15"): r11 kept the last whole view whenever the close look was
     cut off. In the 09:59 frames the cut-off looks were only 5-11 mm from the whole views (the cut went through the near
     face), while wheel odometry carried the old view 2-12 % too far forward and 1-2.4 cm too far sideways on a 4 cm slide
     (the octagon, 45 mm, missed that way: ~9 mm of slack in the jaws). Now a cut-off look is used unless it is SEVERE:
     its length below CUT_SEVERE (0.8) x the longest whole view's (the 08:27 half-block case). Logged either way.
  Below: the v9 description, unchanged.

clear_lane_v9.py - EC545 mission v9 (CJ 2026-12-04, for the 2026-12-09 rescue demo) = v8 + STAGE B: the HELP call.
v8 is unchanged (sim 2026-12-04: 5 of 5 blocks, the pile placed by the camera). NOT RUN YET (sim or real).
  VERSION v9:
  1. HELP BY KEYBOARD (CJ: "for help take user input by keyboard during clearing debris"): type  help  + Enter in the
     mission's terminal at any time. A thread reads the keyboard; every wait and every wheel-control loop of the
     mission checks for the call (check_help) and ends what it is doing (HelpCalled).
  2. THE RESPONSE (CJ: "whatever it was doing stop, if it's holding the debris, just place it down, look towards the
     rescue target without hitting anything"), help_response():
       wheels stopped, arm stopped where it is ->
       a block in the jaws: arm home, then down 16.5 cm straight in front of the robot (the pick reach), open, up.
         That floor is free: it is where the block was picked up, or lane the robot has already cleared.
         A put-down that is already under way at the pile is finished first (it IS placing it down).
       -> arm home -> the camera turns toward the rescue target (arm only; the base does not move, so nothing on the
       floor can be hit; offline, arm model: the fingertips stay 0.24 m above the floor) -> one still look -> the
       mission ends there. Driving to the target is stage C (not built).
     r2 (CJ after the first sim run with HELP, clear_lane_v9_230429: "just drop it ... if robot's body is in the way,
     plan the movement which is fastest to drop without falling on to robot's body"): a held block is no longer
     carried home and set down. drop_plan(): if the block is DROP_MARGIN clear of the robot's outline (measured
     footprint: 0.109 m ahead, 0.148 m behind, 0.087 m to each side of base_link) the jaws open where they are;
     else the arm makes the SHORTEST move (smallest largest-servo change, at HELP_SPEED) to a pose where it is, the
     fingertips never lower than BODY_TIP_MIN while the block is over the body, and the jaws open there.
     The careful put-down in front is kept only as the fallback when no such pose is found.
  2b. r3, THE CARRY CAMERA LOOKS AT THE DROP LOCATION (CJ: "it looks to the same arm position. it should look at the
     drop location, not always left side back all the way possible"): v8 aimed 10 cm behind the drop spot as seen from
     where the base would STOP, which is always the turntable's limit. Now the camera is aimed at the drop location
     as seen from where the robot IS (PILE_LOOK_BACK / PILE_LOOK_IN off it, so the pile's front sits above the held
     block in the image), and it is re-aimed while the base drives: at most every CARRY_AIM_EVERY s, only when the
     wanted pose is CARRY_AIM_MIN pulses or more away, at CARRY_SPEED. Frames taken during a re-aim (+ ARM_SETTLE)
     are not used. On a long carry the drop location is behind the turntable's reach (115 deg) at first: the camera
     then waits at the limit and follows over the last centimetres (offline, arm model: from 6 cm before the stop).
     So small, slow arm moves happen again while the wheels turn (v7 r4 forbade all of them; the drops that rule
     answered came from the jaws having no friction). Home, the first aim and the put-down still wait for the wheels.
  2c. r4, HELP BY VOICE (--voice, real robot; CJ: "just help once"): the LanderPi's WonderEcho Pro firmware only knows
     "Hello Hiwonder" and cannot learn a word ("Study wake" got no answer), and it gives no direction. Its microphone
     is also a USB sound card ("USB PnP Audio Device", 48 kHz, 2 channels), so voice_listener() records it and Vosk
     (offline, small English model, grammar limited to "help" + [unk]) recognizes the word. ONE "help" = the call.
     Robot test 2026-12-05 (Vosk installed in the MentorPi container from the laptop: no internet on the robot):
     5 of 5 "help" heard; "health" and "yelp" were also taken as "help", "hello" was not (CJ: one "help" is enough,
     the room will be quiet). The keyboard still works next to it.
  2d. r5, --real: the camera aims never turn the turntable past REAL_J1_MAX = 869 (CJ: "cap at 869"). The carry camera
     (2b) went to the limit 979, and only 869 was checked on the real robot (side-pose test 2026-11-20). Applies to every
     gaze.py aim and to the HELP drop (G.P_LIM); the IK poses of the pick and the put-down are unchanged.
  3. WHERE THE TARGET IS (CJ: "in simulation, assume it gets the location correctly"): sim = the rescue marker of
     arena_truth_v2.json (--truth), turned into odometry with the start pose stored there; or --target X Y (m in
     odometry, from the start pose) for the real robot until the microphone gives a direction.
  4. ROW SPACING FROM THE JAWS (sim): the held block's place in the row uses the gap the jaws stopped at, not the
     width the camera saw before the grab (v8 sim run: camera 32 / 21 / 22 mm for blocks of 40 / 30 / 25 mm). The
     real robot still uses the camera's width: the gripper reading is not calibrated to mm yet.
  Below: the v8 description, unchanged.

clear_lane_v8.py - EC545 mission v8 (CJ 2026-12-04, for the 2026-12-09 rescue demo) = v7 r5 + THE PILE IS FOUND BY THE
CAMERA. v7 is unchanged (sim 2026-12-04: 5 of 5 blocks, twice). NOT RUN YET (sim or real).
  VERSION v8 (CJ: "it determines everything by vision ... right now it just remembers, so it looks like it's hard
  coded"; "what if the arm faces towards the pile as it backs up and tracks the pile, then drop it down when it gets
  to drop position"):
  1. THE ARM FACES THE PILE WHILE THE BASE BACKS UP. After the grab: lift -> arm home -> (wheels still) the camera
     turns to where the pile is, back-left of the robot (gaze.py; the turntable stops at 115 deg, so the camera sees
     the row outside the line from 0.08 m ahead of the turntable to about 0.30 m behind it) -> the base drives with
     the arm still. Offline (arm model): in that pose the held block is 0.14 m above the floor, inside the robot's
     outline (not above the row), and the direct swing from the grab to it would pass 5-6 cm above the floor in
     front of the robot, so the arm goes home first (the path of v7 r4/r5).
  2. THE DROP SPOT COMES FROM WHAT THE CAMERA SEES. Blocks seen outside the drop-side line near the pile = the pile.
     Its FRONT edge (the end the robot comes from) is the largest "centre + half the block's seen size along the
     lane"; the new block goes PILE_GAP in front of it, by half of its own seen width. The base goal follows.
     Only frames taken while the remembered front is PILE_VIEW behind the turntable are used: closer than that the
     held block hides the near end of the row in the image (offline: it covers the lower third, columns 90-570),
     and a hidden front block would make the pile look shorter than it is.
  3. FALLBACKS. No usable frame by PILE_LOOK_AT (slow vision on the Pi): the base stops there once for a still look.
     Pile still not seen, the first block, or a carry that starts too close to see the front: the remembered spot
     (gather spot, then the front edge of the block put down last). The log says which one decided.
  4. Blocks go down with the wrist straight (servo 5 = 500): the jaws then close along the lane, so a long block
     (gripped across its narrow side) lies with its long side pointing away from the lane and takes only its
     width of the row. The row is still a row: one block wide, PILE_GAP between blocks.
  Below: the v7 description, unchanged.

clear_lane_v7.py - EC545 mission v7, STAGE A (CJ 2026-12-04, for the 2026-12-09 rescue demo) = v5b + wooden debris of any
colour, shape and size (depth only) + a debris count at the start. v5b and v6 are unchanged. NOT RUN YET (sim or real).
  VERSION v7 stage A:
  1. BLOCKS FROM DEPTH: the vision calls block_find.find_blocks() (anything 15-80 mm tall that stands on the floor;
     colour is not used) where v5b called estimate() for red / green / blue. Every block has color "block", so
     "the same cube" in the tracking code now means "the detection nearest the expected place".
     Sim check 2026-12-04 (block_find_once.py, arena of build_arena_v2.py): 10 of 10 blocks, position error <= 4.3 mm.
  2. SURVEY: after the first look the arm goes to the SURVEY pose (camera higher, 22 deg down, 30 deg to the right:
     saw all ten blocks from the start in the sim), one still look, every block is counted as in the lane / right of
     it / left of it, and the arm returns to the boot pose. Without --cubes the mission stops after the number counted
     IN THE LANE (an estimate: far blocks rest on few depth points). --cubes N still sets it by hand, 0 = no limit.
  3. LONG BLOCKS: a block whose length is clearly more than its width (heading_ok) is gripped ACROSS its narrow side:
     the wrist turns so the jaws close at right angles to the long side (cubes as before: any pair of faces).
     The direction comes from the last still look before the grab only.
  4. DEBRIS GATHERED IN ONE PLACE, LEFT OF THE LANE (r2, CJ: "we need to gather debris in one place"): the survey sets
     the gather spot beside the lane, GATHER_BACK before the first block in it. Every block is carried BACK to that
     spot (over lane that is already clear, so no uncleared block is passed while carrying) and put down just
     outside the left line (DROP_SIDE); a taken spot moves the next block CLEAR_R along the line, so the pile is a
     short row. Without a survey count: beside the robot, as v5b. The body still never leaves the lane.
  r5 (2026-12-04, CJ after the first full sim run clear_lane_v7_220240, 5 of 5: "slow ... right now it just remembers,
     so it looks like it's hard coded"; wants the camera to decide when and where to move):
     CONTINUOUS APPROACH. (a) In that run all 432 camera frames taken while driving to a block were thrown away as
     "arm moving": the re-aim timer counted WALL time (TRACK_AIM_EVERY 1 s) and the settle window SIM time (0.6 s),
     and the laptop sim runs at 0.17 x real time, so the arm was re-aimed every 0.17 s of sim time and never settled.
     Both now use the node clock (the real robot is unchanged: there the two clocks are the same).
     (b) While the camera has seen the block within the last TRACK_FRESH s, the base no longer stops FINAL_DIST
     before the pick spot for a still look: it drives on to the pick spot on the camera's running estimate, then
     ONE still look (it gives the block's direction for the wrist) and the grab. Sight lost on the way, or never
     seen while driving (slow vision on the Pi): the stop-and-look approach of v4-v7 r4, unchanged.
  r4 (2026-12-04, CJ after the sim run clear_lane_v7_214154: block 1 placed, block 2 "grabbed but dropped as it went
     backwards"; "grab object, go home, and move towards the pile"):
     WHEELS AND ARM NEVER MOVE TOGETHER WHILE A BLOCK IS HELD. Until r3 the base started for the pile the moment
     the lift began (in that run it had backed up 9 cm one second after the close) while the camera was re-aimed
     at the drop spot. Now: lift straight up -> arm HOME (boot pose) -> drive to the pile with the arm still ->
     stop -> arm above the spot -> down -> open. Every arm move in between obeys CARRY_SPEED. The drop spot comes
     from the remembered lane (and the lane lines the camera sees ahead from the boot pose), not from a camera
     aimed at it. Sim log: the jaw gap after the arm is home, and where in the drive the block left the jaws.
  r3 (2026-12-04, three sim runs lost the block "as the arm rotated to the left"):
     SLOW ARM WHILE HOLDING (CARRY_SPEED): v5b re-aimed the camera at the drop spot every AIM_EVERY = 0.25 s with a
     0.25 s move, and swung to the place pose in 0.8 s: with the block in the jaws that is a ~110 deg whip of the
     turntable in a quarter of a second (the sim arm follows it; the real servos are slower). Now every arm move
     made while holding lasts at least (largest servo change) / CARRY_SPEED, and the next aim waits for the last
     one to finish. Same rule as the egg runs (EC601: slow, staged moves while holding).
     SIM GRIP CHECK: Isaac Sim's joint_states give the two jaw positions, so after the close and before the place
     the log says how far apart the jaws stopped and whether something is between them (the real robot has the
     servo reading for this). Nothing in the jaws after the close -> open, back to LOOK, as on the real robot.
     Measured from the URDF + jaw meshes: the jaws open to 49 mm and close to 11 mm (JAW_OPEN_GAP).
  r2 also: the grab was 10 mm too high in the first sim run (block_find.py took the lowest visible point as the
     block's support; fixed there: blocks stand on the floor).
  5. CLOSE UNTIL CONTACT (real robot only, CJ: "close until it shows contact"): the gripper closes in CONTACT_STEP
     steps and reads the servo after each; when the reading falls CONTACT_LAG behind the command the jaws are on the
     block, and the hold is CONTACT_SQUEEZE past that reading (never above CONTACT_LIMIT). Values from the egg runs
     (EC601 find_near_cube v17+: 8 pulses / 0.25 s, lag 8); squeeze 25 = what the 30 mm cube gets from 410.
     Reads position + temperature only. In the sim there is no servo reading: the fixed close of v5b is used.
     NOT TESTED on the robot: try one block on the table first.
  Not in stage A: stopping past the lane end without a target line (the run ends on the count), the "help"
  interrupt (stage B), the side lane to the rescue target (stage C).
Run (WSL terminal 3; router, Isaac Sim playing with the arena from build_arena_v2.py, landerpi_sim.launch.py running):
  source ~/hiwonder_msgs_ws/install/setup.bash
  cd /mnt/c/isaacsim/EC545/simulation/mission
  LANE_COLOR=yellow RUST_LOG=off python3 clear_lane_v7.py --dry     # one LOOK + the decision, NOTHING moves
  LANE_COLOR=yellow RUST_LOG=off python3 clear_lane_v7.py           # the mission (sim)
  Below: the v5b description, unchanged.

clear_lane_v5b.py - EC545 mission v5b = v5 + two fixes from the yellow-tape run of 2026-11-22 22:40 (log
clear_lane_v5_224018, EC545_robot_logs/mission_logs_1122d). The approach, pick and place are v5's.
Real robot 2026-11-22 22:53, one run on the all-yellow lane: 3/3 cubes + parked, body inside the lines. Not run in sim.
  VERSION v5b (2026-11-22, CJ):
  1. LANE MEMORY AT THE FRAME'S POSE (CJ: "it left the lane, shifted right when it didn't need to", blue cube): while
     cruising, the lane seen in a frame was stored in odometry with the robot pose at the moment the frame was
     PROCESSED, not when it was TAKEN (0.5-1 s earlier). In that run the robot turned from +0.9 to -6.0 deg in between:
     the lane direction was stored as -11.6 deg (frame: -4.7 deg; the still looks before and after: -1.8 to -4.7 deg).
     The robot then lined up at -11.1 deg, believed it was 1.4 cm right of the lane centre and drove out of the lane
     on the right. v5b: remember_lane() gets the pose at the frame's time (pose_f). Still looks are unchanged.
  2. ALL-YELLOW FLOOR (LANE_COLOR=yellow; start line, side lines and target box all yellow, no purple): lane_detect.py
     then reports a yellow line ACROSS the lane as the target, so the start line would look like the target. v5b
     ignores a cross line that lies less than TARGET_MIN m from where the mission started (distance driven + distance
     ahead). Default 1.0 m with LANE_COLOR=yellow, off (0) with blue lanes = v5 behaviour; --target-min M to set it.
  + OPENBLAS_NUM_THREADS=1 is set in the file (vision age 2.1-3.2 s -> 0.5-1.4 s on the robot, 5 runs with the prefix).
  Below: the v5 description, unchanged.

clear_lane_v5.py - EC545 mission v5 = v4 + four changes from the real run of 2026-11-22 (log clear_lane_v4_211755, 3/3 cubes but
4-6 looks per cube; an earlier run the same day pushed a cube). NOT RUN YET (sim or real).
  VERSION v5 (2026-11-22, CJ):
  1. SPEED FLOOR in go-to moves on the real robot (V_MIN_GOTO): park_table.drive_to slows in proportion to the distance left
     (1.5 x error), so the last ~5 cm were commanded below the speed the motors really turn at, while the odometry
     (which counts COMMANDS) said the robot arrived. Log: believed 0.10 m from the pick spot, the still look said 0.12-0.14;
     a commanded 14 cm move covered ~11 cm, 1-3 cm corrections moved 1-12 mm. v5: drive_to5(), never below V_MIN_GOTO
     until inside the tolerance (--real only; sim unchanged).
  2. GRASP_TOL 0.012 -> 0.020 m: the arm reaches to where the camera saw the cube, the base need not be that exact.
  3. FINAL_DIST 0.10 -> 0.15 m: the moving approach never saw the cube ("seen 0 times while driving"), so the still
     looks start earlier.
  4. CRUISE BLIND GUARD (BLIND_MAX): cruise showed a vision age of 2.1-2.6 s = ~0.5 m of travel per processed frame at
     0.21 m/s. v5: the wheels stop when the robot is more than BLIND_MAX from the place where the newest processed
     frame was TAKEN, and go on when a newer frame arrives. Slower, but a cube cannot be reached before it is seen.
  + the PICK log line now gives the cube side direction, the jaw direction and the wrist axis sign (CJ: the wrist
    rarely turns the right way on the real robot; cause not known yet, the wrist logic itself is unchanged).
  Below: the v4 description, unchanged.

clear_lane_v4 - EC545 mission v4 = v2 tuned for the REAL robot (slow vision on the Pi), SIMULATION FIRST: drive down the lane, take every cube found inside it out of the lane,
come back, and stop in the target box. Built from what already works: lane_detect.py + estimate.py (camera),
pick.py (Hiwonder IK + servo_controller), park_table.drive_to (odometry go-to-pose).

States (one per FSM block, so the EC545 FSM can take them over):
  LOOK     arm in the boot pose, robot still: one camera frame -> lane (blue lines) + cubes + target (purple line)
  CRUISE   (default) drive CONTINUOUSLY down the lane, steering from every new frame (lateral offset + heading);
           heads for the nearest in-lane cube and slows near it; stops when the cube is within HANDOFF_X (arm tracking
           takes over) or the purple line is within PARK_SEE. --steps: the old FOLLOW (step STEP m, stop, look)
  APPROACH (default, concurrent) the base drives to the pick spot WHILE the arm keeps the camera on the cube
           (gaze.py, re-aimed every AIM_EVERY s, cube re-measured from every frame with the pose at that frame's
           time); PRE_START from the spot the arm goes to pre-grasp while the base finishes; grasp, close, and the
           lift runs while the base already moves on. --steps: the old aim -> stop -> look -> step version
  PICK     pick.py top-down pick of the cube (the arm turns if the cube is off to the side)
  PLACE    the drop spot is just outside the lane line NEARER to the robot (DROP_OUT beyond the line centre, beside
           the turntable); the robot shifts toward that line (continuously, default) but stays in the lane, the
           camera watches the spot,
           re-measures the line and moves the spot along if another cube is there; the arm reaches out and puts the
           cube down. Then the arm goes back to the boot pose and the mission LOOKs again from where it is (no return)
THE BODY NEVER LEAVES THE LANE: every drive goal is clamped so the robot's footprint (half width HALF_W) stays
inside the lane lines (minus the tape and LANE_MARGIN), with the robot kept parallel to the lane. The lane is
re-measured at every look and remembered in odometry between looks.
  PARK     target (purple) line seen within PARK_SEE m: drive forward until the robot centre is TARGET_IN m past it
  DONE / ABORT
"In the lane" = between the fitted left and right blue lines at the cube's distance, ignoring the green tape.
"At the target" = the purple crossing line measured by the camera; the last part is driven by odometry because the
camera can't see closer than ~0.35 m (sim, boot pose). If the tracked cube is missed LOST_MAX looks in a row, the
approach finishes on the last estimate (odometry).

VERSION v1 (2026-11-19): continuous lane driving (CRUISE); the arm tracks the cube while the base closes in; pre-grasp
while the base finishes; wrist turned so the jaws close on two faces; the lift and the move to the lane edge at the
same time; arm home while the next look starts. v0 (clear_lane_v0.py) is the step-and-look version.
VERSION v2 (2026-11-19, CJ's notes on v1): wheels faster everywhere and never crawling (the real DC motors misbehave
at very low speed: V_MIN_TRACK, V_SLOW), the camera is processed in a background thread so the wheels get a new
command at CONTROL_HZ while the vision works, and the place no longer hesitates: the arm moves to the place pose
during the carry and puts the cube straight down when the base arrives (no slow swing-over, no extra stop); after letting go
the jaws rise straight up LIFT_CLEAR before the arm swings home (it hit the placed cube before).
VERSION v4 (2026-11-20, first real runs of v2: it hit the blue cube at full speed and missed the green one): on the
Pi one camera frame took 0.9-1.8 s to process (sim ~0.1 s), so v2 judged the cube distance from a frame that was
25-50 cm old and handed over to the arm too late (cube already in the camera's blind zone, < ~22 cm). v4:
  1. VISION_STRIDE = 2: the vision uses every 2nd pixel (rgb, depth, K scaled). Offline on the two real frames of
     2026-11-17: lane detection 3-6x faster, cube positions unchanged within 1 mm (stride 3 lost short lines).
  2. Lag compensation in CRUISE: each seen cube is put into odometry with the robot pose AT THE FRAME'S TIME, and its
     distance is re-computed from the CURRENT pose at every wheel command (CONTROL_HZ), between frames too. Speed and
     hand-over use that distance, not the frame's.
  3. HANDOFF_X = 0.65 (v2 BLIND_X 0.42): the arm starts tracking the cube while it is still well inside the camera's
     view; the approach then drives to the cube's odometry position (TRACK).
  The CRUISE log shows the vision age (now - frame time) so the real lag can be read from the CSV.
  CAMERA STILL (v4, 2026-11-20, CJ: "when the arm moves the camera also moves, so it thinks it's there but it's not"):
  on the real robot the joint states are the COMMANDED positions, so while the arm moves (or lags) the camera pose
  used for a frame is wrong. While closing in, the arm re-aims at most every TRACK_AIM_EVERY s, and frames taken
  during a re-aim (+ ARM_SETTLE) are ignored. The approach is slower (V_TRACK 0.12, v2 0.25).
  LIVE GRAB (v4, 2026-11-20, CJ: v4 still grabbed short): the moving approach stops FINAL_DIST from the pick spot.
  Then, up to FINAL_LOOKS times: base still, arm aims the camera at the cube, one FRESH frame (taken with the robot
  still, so it is not stale), cube re-measured, base corrected slowly; until the cube is within GRASP_TOL of the grasp
  spot. Only then pre-grasp and grasp, from that last live measurement. This is v0's approach, which worked on the
  real robot; the faster part (cruise + tracking) is kept up to FINAL_DIST.
  RE-FIND (v4, run 2026-11-20 19:17: the blue cube was handed over from a 2.26 s old frame, the aimed looks missed it,
  two back-ups took the robot away and the grab at the stale estimate had no IK -> ABORT): a live look accepts the
  same-colour detection within LIVE_GATE; if the aimed look misses, a WIDE look from the boot pose (sees ~0.28-0.95 m)
  searches within WIDE_GATE; back up only if the estimate is closer than NEAR_X; if the cube is still not found, or
  the base doesn't settle at the grasp spot, or the pick has no IK, the mission goes back to LOOK (no ABORT).
  Recording: npz uncompressed, png only for live / grab / handoff (less CPU next to the vision thread).
  LOOK AFTER PLACE (v4, run 2026-11-20 19:35: 3/3 cleared, but blue and green were handed over at 0.30 / 0.21 m from
  1.4-1.7 s old frames; the robot reached green and pushed it): after each place the arm goes home (waited for) and
  the mission does a still LOOK; a cube already within HANDOFF_X goes straight to the approach, else CRUISE.
  STOP AFTER N CUBES (v4, CJ: "get rid of target for now, stop after removing 3 cubes"): the mission ends (DONE, arm
  home) once --cubes N cubes are cleared (default 3). The purple target / PARK is OFF unless --park is given.
  BACKWARD (v4, CJ: "think about going backward as well, very close"): if a live look can't see the cube (it is too
  close to the robot / under the gripper, or the camera can't be aimed at it), the robot backs up BACKUP_STEP straight
  along the lane (body still inside it) and looks again, up to MAX_BACKUPS times. Every base correction is a
  holonomic go-to-pose, so a pick spot BEHIND the robot (overshot cube) is reached by reversing.
  RECORDING (v4, 2026-11-20, to see why grabs miss): folder rec_v5_<time>/ next to the CSV. Saved in a background
  thread (the wheel loop never waits for the disk): every frame the vision thread hands to the APPROACH (tag approach),
  the frame at the hand-over (handoff) and a fresh frame with the arm at the grasp pose just before the gripper
  closes (grab). Each = <n>_<tag>.png + .npz (rgb, depth, full-res K, camera pose T in base_footprint, T_out,
  robot odom pose at the frame, cube estimate in base_link and odom, base error to the pick spot) + a line in
  snapshots.csv. With --real, right before closing it also reads servos 1-5 once (position + temperature only,
  servo_check.Reader) and logs commanded vs real pulses (does the arm sag short of the cube?). --no-rec turns it off.
Run (WSL terminal 3; router, Isaac Sim playing with the arena from build_arena.py, landerpi_sim.launch.py running):
  source ~/hiwonder_msgs_ws/install/setup.bash
  cd /mnt/c/isaacsim/EC545/simulation/mission
  RUST_LOG=off python3 clear_lane_v5.py --dry        # one LOOK + the decision, NOTHING moves
  RUST_LOG=off python3 clear_lane_v5.py              # the mission (sim)
  Real robot (container): LANE_COLOR=yellow python3 -u clear_lane_v5b.py --real --speed 0.75 --park
Every state change is printed and logged to clear_lane_<time>.csv.
REAL ROBOT: refused unless --real is given. The wheels move: only when CJ says so, after the wheel tests.
"""
import argparse, csv, itertools, json, math, os, queue, sys, threading, time

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")   # v5b: BEFORE numpy is imported
import numpy as np   # noqa: E402
import rclpy
from rclpy.executors import SingleThreadedExecutor
try:                                   # rclpy on the robot (Humble) may not have it: then the default handler
    from rclpy.signals import SignalHandlerOptions
except ImportError:  # pragma: no cover
    SignalHandlerOptions = None
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import CameraInfo, Image, JointState
from nav_msgs.msg import Odometry
from servo_controller_msgs.msg import ServosPosition, ServoPosition
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "real_demo", "robot_home", "perception"))
sys.path.insert(1, os.path.join(HERE, "..", "..", "real_demo", "robot_home"))      # v4: servo_check.Reader
import survey_lidar as S   # noqa: E402
import park_table as P     # noqa: E402
import pick as PK          # noqa: E402
import gaze as G           # noqa: E402
from estimate import estimate, depth_m, floor_plane               # noqa: E402  (r6: depth_m, floor_plane)
from block_find import find_blocks                                 # noqa: E402  (v7)
import block_find as BF                                            # noqa: E402  (v10)
from cow_find import find_cow                                      # noqa: E402  (v10 r8)
import cow_find as CFM                                             # noqa: E402  (v12 r8: WHITE_MIN for the close look)
from estimate_once import NS, img_to_np, quat_to_T, to_optical    # noqa: E402
from lane_detect import detect_lane, lane_lines_all, pick_cube, y_at               # noqa: E402
import lane_detect as LDM                                          # noqa: E402  (v5b: LANE_COLOR)
LDM.LANE_W_OK = (0.30, 0.60)   # v12 r18 (3): the lane is ~0.47 m wide now (lane_detect: 0.30-0.50)
LANE_W_DEV = 0.06              # m, v12 r18 (3): before HELP, a two-line look this far from the learned width is rejected
PILE_SKIP = 0.07               # m, v12 r18 (1): a detection this close to a put-down spot of the clearing is that pile

BOOT = [500, 730, 130, 100, 500]   # real robot home/boot pose (servos 1-5), also the sim default (set_home_pose.py)
SURVEY = [375, 500, 500, 42, 500]  # v7: survey pose (gaze.py model: camera 0.32 m up, 22 deg down, 30 deg right; servo 4 is
                                   # at its limit 42: try it by hand on the real arm before a real run)
COW_CLEAR = 0.08     # m, v10 r8: a detection this close to the remembered cow is the cow (or a piece of it): not debris
COW_MOVED = 0.10     # m, v10 r8: the cow is logged again only when seen this far from where it was
COW_SWEEP = (500, 750, 250, 869, 0)   # v10 r8: turntable pulses of the HELP sweep (survey pose; 250 = 60 deg, the camera
                                      # sees ~74 deg across; clamped to G.P_LIM)
SURVEY_RANGE = 3.0   # m, v7: depth range of the survey look (the mission looks use block_find.MAX_RANGE 1.5)
DROP_SIDE = 0.0      # v7: +1 = debris always goes outside the LEFT lane line, -1 = right, 0 = the nearer line (v5b)
                     # (r12, CJ: no gathering -> 0, the nearer line, as the baseline; v7-r11: 1.0 for the pile)
GATHER = False       # v10 r12 (CJ: "scrap gathering debris at one place. just move it aside outside the line like the
                     # baseline"): False = each block goes down outside the line BESIDE where it was picked; True = the pile (v7-r11)
CARRY_SPEED = 200.0  # pulses/s, v7 r3: fastest any arm servo moves while a block is in the jaws (choice; egg runs: 80)
JAW_OPEN_GAP = 0.05375 # (v11 r7: 0.049 + 4.75 mm, convex-decomposition jaw colliders)
# m, v7 r3: gap between the jaws' inner faces when open (URDF: jaw origins +0.0368 / -0.0382 m, each
                     # jaw mesh reaches 0.013 m inward; each jaw travels 0.0115995 m per rad of gripper_base_joint, up to 0.019 m)
SIM_HOLD_MIN = 0.003 # m, v7 r3 (sim): jaws stopped this much wider than their command = something is between them
PILE_GAP = 0.02      # m, v8: free floor left between two blocks of the pile (choice; block_find merges blocks closer than ~1.6 cm)
PILE_LOOK_BACK = 0.03  # m, v9 r3 (v8: 0.10 from the stop pose): the carry camera aims this far behind the drop spot ...
PILE_LOOK_IN = 0.05    # m, v9 r3: ... and this far toward the robot (offline, arm model: the spot and the pile's front then stay
                       # above the held block in the image from 0.30 to 0.10 m before the stop; servo 4 is at its limit)
CARRY_AIM_EVERY = 0.5  # s (node clock), v9 r3: the carry camera is re-aimed at most this often ...
CARRY_AIM_MIN = 60.0   # pulses (14 deg), v9 r3: ... and only if a servo would move at least this far (choice: the camera sees
                       # 35 deg to each side, and every re-aim costs frames)
PILE_VIEW = (0.16, 0.32)   # m, v8: frames count for the pile while its remembered front is this far BEHIND the turntable
                     # (offline, arm + camera model: nearer than ~0.15 m the held block hides it, beyond ~0.30 m it is out of the image)
PILE_LOOK_AT = 0.22  # m, v8: no usable frame by the time the front is this far behind the turntable -> stop once, still look
PILE_ZONE = (0.0, 0.14)    # m beyond the drop-side line's centre: blocks seen there belong to the pile (DROP_OUT is 0.045)
PILE_BACK, PILE_AHEAD = 0.45, 0.12   # m along the lane, behind / ahead of the remembered drop spot: the rest of the pile zone
BODY_BACK = 0.148    # m, v9 r2: robot rear behind base_link (fast_grab.py LENGTH_BACK, measured footprint). Front = park_table.FRONT
                     # (0.1087), half width = HALF_W (0.0867)
BASE_UP = 0.054      # m, base_link above the floor (URDF base_footprint_to_base_link)
DROP_MARGIN = 0.03   # m, v9 r2: free floor between a dropped block's edge and the robot's outline (choice)
BODY_TIP_MIN = 0.15  # m above the floor, v9 r2: fingertips at least this high while a held block is over the body (the carry
                     # poses have 0.165-0.17; offline, arm model)
HELP_SPEED = 400.0   # pulses/s, v9 r2: arm speed of the move that gets a held block clear of the body (= AIM_SPEED; choice)
HELP_FALL = 0.3      # s, v9 r2: after the jaws open, before the arm moves again (a 0.17 m fall takes 0.19 s)
HELP_LOOK_D = (1.0, 0.6, 1.5, 2.0)   # m from the turntable, v12 r6 (2): looks along the given direction, in this order
HELP_AIM_Z = 0.0     # m in base_link (about 6 cm above the floor), v9: height of the point the camera aims at on the rescue target (choice)
OBST_LEN = 0.09      # m, v10: a detection this long or longer, centred in the lane, is an obstacle (choice: bar ~115 mm,
                     # longest wooden block ~62 mm, cardboard tube lying ~76 mm; CJ's measurements 2026-12-04)
OBST_MAX_W = 0.035   # m, v10 r2: ... and at most this wide (the bar read 18-23 mm; r1 made squares of 93-126 mm obstacles)
V9_SIZE_MAX = 0.12   # m, v10 r2: any other detection longer than this is dropped, as block_find did in v9
OBST_MARGIN = 0.04   # m, v10: free floor kept between the robot's outline and an obstacle when going around (choice)
OBST_MATCH = 0.025   # m, v10 (r2: 0.05 hid a block lying 6 cm from the bar's axis): a detection centred this close to an
                     # obstacle (beyond its half width) is that obstacle
BAR_NEAR = 0.20      # m, v11 r3: an object this close to a remembered bar's axis -> check the bar first (choice: beside
                     # the block or within one body width of the put-down slide)
BAR_BACK_MAX = 0.40  # m, v11 r3: the put-down moves at most this far along the lane (back or ahead) to clear a bar (choice)
PLACE_SPACING = 0.06 # m, v11 r3: a moved put-down keeps its drop spot this far along the lane from an earlier one (CJ agreed)
OBST_SIZE_MAX = 0.30 # m, v10: block_find.SIZE_MAX (0.12) raised to this, so a long bar is still seen (v11 r8: 0.20 -> 0.30)
GATHER_BACK = 0.10   # m, v7 r2: the gather spot lies this far BEFORE the first block in the lane (choice)
CONTACT_PRE = 275.0  # v10 r3: one fast move to here first (jaws ~49 mm apart; the 11/16 calibration: 30 mm cube touches
                     # at ~385, ~5.6 pulses per mm; real contacts seen 2026-12-05: 305, 319, 367)
CONTACT_PRE_DT = 0.3 # s for that move
CONTACT_STEP = 16.0  # (v11 r8: 12 -> 16) pulses per step of the contact close (v10 r3: 12, a too-early contact is fixed by the press check;
                     # v7: 8, egg runs)
CONTACT_DT = 0.10    # s per step (v11 r8: 0.15 -> 0.10; v10 r3; v7: 0.25)
PRE_MARGIN = 5.0     # mm, v11 r8 (2): the fast pre-close stops this much wider than the straight-down look's width
PRESS_LAG = 20.0     # pulses, v10 r5 (r3: 12): the SETTLED servo this far below its hold command = the jaws press on the block
SETTLE_GAP, SETTLE_TOL, SETTLE_TRIES = 0.15, 2.0, 5   # v10 r5: s between two gripper readings, pulses = "stopped", tries
GRASP_TIP_MIN = 0.006  # m, v10 r5: the fingertips aim at least this high above the floor at the grab (v11 r4: 0.012 -> 0.006)
GRIP_DEPTH_MAX = 0.018 # m, v11 r4 (1): fingertips at most this far below the object's top (r6: 0.024 -> 0.018; palm 29 mm in)
GRIP_DEPTH_ROUND = 0.024 # m, v11 r6: the same for a ROUND top (lying tube): its widest line is at half its height
ROUND_BELOW = 0.002    # m, v11 r6: round top -> fingertips this far below its middle (when the depth limit allows)
ROUND_RATIO = 0.93     # v11 r6: top height at the edges / in the middle below this = round (run 000950: flat 1.00, tube 0.87)
TIP_Z_CORR = 0.0043   # m, v11 r5 (3): IK targets raised this much (DH tool point 4.0-4.5 mm above the URDF fingertips)
BODY_SELF_MARGIN = 0.02 # m, v11 r5 (2): a detection this close to / inside the robot's outline is the robot itself
BAR_SIDE_MARGIN = 0.02 # m, v11 r4 (3): free floor kept between the body and a bar at the pick spot / on the way to it
# v11 r4 (2): straight-down camera poses (servos 2, 3, 4) by distance (m) of the object from the turntable axis; servo 1
# turns to its bearing. Searched offline with gaze.py (cam_pose / tip_pos) for a 40 mm top; checked at 25 and 50 mm.
# v11 r9 (3): searched again for the HIGHEST camera with tilt <= 15 deg, a 40 mm top within 1.5 deg of the image centre
# (25 / 50 mm tops within 2.4 deg), fingertips >= 8 cm above the floor: camera 0.18-0.21 m above the floor (r4: 0.16-0.18)
DOWN_POSES = [(0.08, (640, 100, 42)), (0.09, (660, 100, 42)), (0.10, (670, 105, 42)), (0.11, (650, 130, 42)),
              (0.12, (615, 165, 42)), (0.13, (585, 195, 42)), (0.14, (560, 220, 42)), (0.15, (545, 235, 42)),
              (0.16, (515, 265, 42)), (0.17, (480, 300, 42)), (0.18, (450, 330, 42)), (0.19, (410, 370, 42)),
              (0.20, (370, 410, 42))]
RELEASE_DROP = 0.015   # m, v10 r5: the block is released this much higher than it was gripped (a short drop)
                     # (choice; 11/16: 400 held the 30 mm cube, ~15 past its touch)
BLOCK_D2, BLOCK_D4 = 10, 15   # pulses, v10 r4: servo 2 / servo 4 this far from the grasp pose = the arm is blocked (item 1)
CONTACT_REF, CONTACT_PER_MM = 385.0, 5.6   # v10 r4: gripper pulse where the jaws are 30 mm apart, pulses per mm (11/16)
SAME_MM = 3.0        # mm, v10 r7: two touches this close = the same width (round or square block)
WIDE_MM = 46.0       # mm, v10 r4: a long block touched wider than this was taken along its length (narrow sides
                     # 28-40 mm, lengths 47-62 mm, CJ's measurements; real contacts: 42-44 mm right, 52 mm wrong)
SQUARE_TOL = 0.008   # m, SY (TASK_229 b): a turned grip (attempt 2) within this of the first width that presses = a roughly
                     # SQUARE object: keep the turned grip (2026-12-05 17:36: 47 / 51 mm, the rule turned back and crashed). --square-tol M
PRESS_STEP = 10.0    # pulses, v10 r3: the hold is raised by this until the jaws press
CONTACT_LAG = 8.0    # pulses: servo reading this far behind the command = the jaws are on the block
CONTACT_SQUEEZE = 25.0   # pulses past the contact reading for the hold (choice: the 30 mm cube gets 410 - 385)
J2_OFFSET = 8            # pulses, v10 r13, --real: added to servo 2 at the grasp pose (2026-12-05 09:54: servo 2 read 7-8
                         # below its command at every grab = fingertips 4-5 mm lower and ~8 mm nearer than commanded, gaze.py
                         # model; +10 pulses = about +5 mm up, +6 mm forward). --j2-offset N
SQUEEZE_MAX = 45.0       # pulses, v10 r7: highest --squeeze (choice; the press check may still add PRESS_STEPs, up to CONTACT_LIMIT)
CONTACT_LIMIT = 560.0    # v11 r8: 450 -> 560 (~0 mm apart; 450 = ~18.4 mm). v10 r5 (v7: 420, when 420 was a FIXED close that overshot and heated on the 30 mm cube, 2026-11-16):
                         # the contact close is never commanded past this; its squeeze is capped by the press rule
GRIP_OPEN = 150
REAL_J1_MAX = 869    # v9 r5, --real: turntable (servo 1) pulse limit for camera aims; 869 = left side pose checked 2026-11-20
REAL_GRIP_OPEN = 201   # real LanderPi: the open stop is ~201; 150 (Hiwonder's boot value) pushes on it and heats (2026-11-16)
REAL_GRIP_CLOSE = 410  # (v5 r4, CJ: grip not firm; v4 400) real LanderPi. 2026-11-16: 400 holds the 30 mm cube (gap ~12), 420
                       # overshoots and heats. 2026-11-22 at 400: 13-31 below the command at the close, 2-5 below seconds later
GRASP_X = 0.165      # m ahead of base_link: cube centre for the pick (turntable axis +0.0446 + reach 0.12 = real taught spot 16.4 cm)
HANDOFF_X = 0.65     # m, cube closer than this: the arm starts tracking it (v4; v2 BLIND_X 0.42 was too late on the
                     # real robot: the boot-pose view ends at ~0.22 m and the Pi's frames are ~1 s old) (choice)
TRACK_WHOLE_N = 5      # v11 r2: the last this many WHOLE views of the block while driving in are remembered (grip direction)
TRACK_FRESH = 1.5      # s (node clock), v7 r5: a sighting of the block from a moving frame this recent = "in sight" (one
                       # re-aim cycle is TRACK_AIM_EVERY, of which AIM_DUR + ARM_SETTLE is blind) (choice)
TRACK_AIM_EVERY = 1.0  # s, v4: re-aim the camera at most this often while closing in (v2 AIM_EVERY 0.25 kept the arm,
                       # and so the camera, moving nearly all the time)
AIM_DUR = 0.4        # s, v4: duration of one re-aim move
ARM_SETTLE = 0.2     # s, v4: after a re-aim, frames taken before aim end + this are NOT used (camera was moving)
LOOK_AFTER_PLACE = True  # v4: after a place, arm home (waited for) + a still LOOK before cruising on (v2 cruised on
                         # while the arm swung home: the moving camera found the next cube late, run 2026-11-20 19:35)
FINAL_DIST = 0.15    # (v5; v4 0.10) m, base this close to the pick spot: stop driving on the moving estimate, switch to LIVE looks (v4)
LIVE_GATE = 0.15     # m, v4: in a live look, the same-colour detection nearest the estimate within this is the cube
                     # (TRACK_GATE 0.08 was too tight for an estimate from a 2 s old frame, run 2026-11-20 19:17)
WIDE_GATE = 0.30     # m, v4: same, in the wide look from the boot pose
WIDE_GATE_NEAR = 0.08  # m, v12 r16: the wide look's gate when the estimate is closer than NEAR_X (the boot view's blind zone)
NEAR_X = 0.30        # m, v4: back up only if the estimate is closer than this (camera's blind zone / under the gripper)
BACKUP_STEP = 0.08   # m, v4: cube not in view in a live look (too close / under the gripper): back up this far, look again
MAX_BACKUPS = 2      # v4: at most this many back-ups per cube (choice)
FINAL_LOOKS = 6      # v4: max stop -> aim -> fresh look -> correct cycles before the grab (v0's approach, which worked on
                     # the real robot on 2026-11-20)
VISION_STRIDE = 2    # v4: use every 2nd pixel of the camera images (lane 3-6x faster offline, cubes within 1 mm)
STEP = 0.15          # m per FOLLOW step (choice)
APPROACH_STEP = 0.15 # m, max forward move per APPROACH step (choice)
V_MAX = 0.25         # m/s for go-to-pose moves (v2; v1 0.18, v0 0.12)
DROP_OUT = 0.080     # m, drop spot beyond the lane line's centre (SY 2026-12-05, TASK_225: 0.045 left the blocks ON the yellow
                     # tape in real runs 2-3 although odometry put them 42 mm past it; +35 mm, --drop-out M; was: tape half
                     # 0.012 + cube half 0.015 + 0.018)
TURN_X = 0.0446      # m, turntable axis ahead of base_link (gaze.AX); the drop spot goes beside it
HALF_W = 0.0867      # m, robot half width (fast_grab.py, measured footprint)
TAPE_HALF = 0.012    # m, half the blue tape width (build_arena.py choice)
CUT_SEVERE = 0.8     # v10 r15: a cut-off live look is used unless its length is below this x the longest whole view's
                     # (09:59: mild cuts were 5-11 mm from the whole views, odometry-carried views up to 24 mm off sideways)
PLACE_SHIFT = 0.025  # m, v10 r14 (CJ: blocks put down left were not completely out of the lane; "use its wheels to shift"):
                     # at the put-down the base slides this much nearer the line than lane_limit and the drop spot moves out
                     # the same, so the arm reaches as before. Body side then LANE_MARGIN - PLACE_SHIFT = 1 cm inside the tape.
                     # --place-shift M (0 .. LANE_MARGIN - 0.005)
LANE_MARGIN = 0.035  # (v5 r2; v4 0.010) m, kept between the robot's side and the tape. Real runs 2026-11-22: after a place the camera
                     # showed the robot 2.0-2.4 cm further out than the odometry limit (sideways moves overshoot), i.e. on the tape
PARK_SEE = 0.80      # m, purple line closer than this -> park (it's visible from ~0.35-0.81 m in sim)
TARGET_IN = 0.20     # m, robot centre this far past the purple line = middle of the 40 cm target box
MAX_STEPS = 60       # LOOKs before giving up
MAX_TRAVEL = 4.0     # m of forward travel before giving up (lane 1.95 m + target)
SETTLE = 0.4         # s (sim) still before a look (was 0.6)
GRASP_TOL = 0.020    # (v5; v4 0.012) m, cube this close to the grasp spot (seen by the camera) -> pick
TRACK_GATE = 0.08    # m, a detection of the same colour this close to the prediction = the tracked cube
LOST_MAX = 3         # looks in a row without the cube -> continue on the last estimate (odometry)
CLEAR_R = 0.07       # m, another cube closer than this to the drop spot -> move the drop spot further out
LINE_GATE = 0.08     # m, a seen blue line this close to the remembered lane line = the same line
AIM_SPEED = 400.0    # pulses/s for gaze moves (choice)
# continuous driving (CRUISE): the robot keeps moving and steers from every new frame
V_CRUISE = 0.28      # m/s forward along the lane (v2; v1 0.18) (choice)
V_SLOW = 0.12        # m/s, slowest forward speed when closing in on a cube (v2; v1 0.05) (choice)
SLOW_DIST = 0.20     # m, start slowing this far before the hand-over distance (v2; v1 0.30) (choice)
K_LAT, VY_MAX = 2.0, 0.15      # lateral gain (1/s) and limit (m/s) (v2; v1 1.5, 0.10) (choice)
K_HEAD, WZ_MAX = 1.5, 0.5      # heading gain (1/s) and limit (rad/s) (choice)
LOST_S = 2.0         # s (wall) without a good lane frame AND past LANE_MEMORY -> stop and LOOK (v2: was 1.0)
LANE_MEMORY = 0.40   # m: without a fresh lane frame, steer from the lane remembered in odometry for this far (v2)
V_MEMORY = 0.15      # m/s while steering from the remembered lane (v2)
CRUISE_MAX_S = 60.0  # s (wall) per cruise, safety
# concurrent approach / pick / carry (default): base and arm move at the same time
K_POS = 2.5          # 1/s, base position gain toward the goal pose (v2; v1 1.2) (choice)
V_TRACK = 0.12       # m/s, max base speed while closing in on the cube / carrying (v4, CJ: slower approach; v2 0.25,
                     # v1 0.14) (choice)
V_MIN_GOTO = 0.10    # m/s, v5: slowest commanded speed in a go-to move on the REAL robot until inside the tolerance (choice; the
                     # real minimum is not measured yet: speed_test.py). 0.03 s control period x 0.10 = 3 mm per cycle < POS_TOL 10 mm
BLIND_MAX = 0.15     # m, v5: CRUISE stops the wheels this far from where the newest processed frame was taken (choice;
                     # must stay well under [farthest cube seen ~0.57 m] - [camera blind zone ~0.22 m])
GRIP_HOLD_MIN = 6    # pulses, v5 r3: the gripper servo stopped at least this far BELOW its close command = something is in the jaws
                     # (real runs 2026-11-22 with a cube: 12-27 below; an empty close is NOT measured yet, expected ~0) (choice)
LINE_CHECK = False   # v5 r4: --linecheck. OFF by default (never run on the robot yet): stopped at the lane edge, aim the camera at the
                     # drop spot, one still look, put the cube beyond the line SEEN. Off = v4 behaviour (remembered lane)
REAL = False         # v5: set by --real
TARGET_MIN = 0.0     # m, v5b: a cross line closer than this to the mission's START position is not the target (it is the
                     # start line). 0 = off (blue lanes: the target is purple). Set in main(): 1.0 with LANE_COLOR=yellow,
                     # or --target-min (choice; RASTIC: start line 0.24 m ahead at the start, target ~2.2 m)
WRIST_REAL_SIGN = -1.0   # v5 (CJ, on the robot 2026-11-22): the REAL wrist (servo 5) turns the OPPOSITE way to the model for the
                         # same pulse change, so the turn is mirrored on the real robot. Sim: +1 (the sim wrist follows the model)
V_MIN_TRACK = 0.08   # m/s, slowest non-zero base speed: the real DC motors stall / jerk below this (v2; v1 0.02) (choice, measure)
AIM_EVERY = 0.25     # s (wall) between camera aims while moving
PRE_START = 0.08     # m from the pick spot: the arm leaves the camera aim and goes to the pre-grasp pose
SETTLE_TOL = 0.010   # m, base this close to its goal -> stop and grasp
PLACE_TOL = 0.015    # m, base this close to the lane-edge spot -> put the cube down (v2)
PASS_NEAR, PASS_GROW = 0.06, 0.01   # m, v10 r9: once within PASS_NEAR, the distance growing by PASS_GROW = it went past: stop
GOAL_MOVED = 0.01    # m, v10 r10: the carry goal moving more than this restarts the pass rule
CARRY_QUIET = 0.10   # m, v10 r9: closer than this to the spot, the camera thread pauses (it slowed the wheel loop: guess)
PRE_PLACE = 0.12     # m from the lane-edge spot: the arm goes to the place pose while the base finishes (v2)
CONTROL_HZ = 20.0    # wheel commands per second while the vision runs in its own thread (v2)
T_PUT, T_RELEASE = 0.45, 0.35   # s, put down + open (v2; v1 used pick.py place: swing 1.35 + 0.6 + 0.7 + 0.6 + home 0.9)
LIFT_CLEAR = 0.05    # m, after letting go the jaws rise STRAIGHT UP this far before the arm swings home: the jaw tips
                     # start ~8 mm below the cube's centre, so 0.05 m puts them ~2.7 cm above its top (v2, CJ 2026-11-19)
T_CLEAR = 0.35       # s for that vertical lift
TRACK_MAX_S = 240.0  # s (wall), safety (v7 r2; v5b 90: a carry back to the gather spot is longer, and the sim runs at ~0.17 x real time)


class Mission(S.Survey):
    def __init__(self):
        super().__init__()
        self.rgb = self.depth = self.cinfo = None
        self.create_subscription(Image, NS + "/rgb0/image", lambda m: setattr(self, "rgb", m), 2)
        self.create_subscription(Image, NS + "/depth0/image_raw", lambda m: setattr(self, "depth", m), 2)
        self.create_subscription(CameraInfo, NS + "/depth0/camera_info", lambda m: setattr(self, "cinfo", m), 2)
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.js = {}
        self.create_subscription(JointState, "/controller_manager/joint_states", self.on_arm, 50)
        self.odom_hist = []         # (t, x, y, yaw), for the robot pose at a camera frame's time while moving
        self.cube_handoff = None    # (colour, cube odom xy, cube z) from CRUISE to the approach
        self.lane_o = None          # (x, y, yaw, width): lane centre point + direction in odom, from the last good look
        self.start_xy = None        # v5b: odom position where the mission started (start line vs target, TARGET_MIN)
        self.create_subscription(Odometry, S.ODOM_TOPIC, self.on_odom_hist, 50)

    def on_odom_hist(self, m):
        q = m.pose.pose.orientation
        self.odom_hist.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                               m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        del self.odom_hist[:-400]

    def pose_at(self, t):
        """robot odom pose (x, y, yaw) at sim time t (interpolated); the latest pose if t is outside the history"""
        h = self.odom_hist
        if not h or t >= h[-1][0]:
            return (self.pos[0], self.pos[1], self.yaw)
        for i in range(len(h) - 1, 0, -1):
            if h[i - 1][0] <= t:
                (t0, x0, y0, a0), (t1, x1, y1, a1) = h[i - 1], h[i]
                k = (t - t0) / max(t1 - t0, 1e-9)
                return (x0 + k * (x1 - x0), y0 + k * (y1 - y0), a0 + k * S.wrap(a1 - a0))
        return h[0][1:]

    def send_nb(self, pulses=None, grip=None, dur=0.3):
        """servo command WITHOUT waiting (the base keeps moving meanwhile)"""
        m = ServosPosition(); m.duration = float(dur); m.position_unit = "pulse"
        if pulses:
            m.position = [ServoPosition(id=i + 1, position=float(v)) for i, v in enumerate(pulses)]
        if grip is not None:
            m.position.append(ServoPosition(id=10, position=float(grip)))
        self.servo.publish(m)

    def remember_lane(self, lane, pose=None):
        """store the lane centre line in odom (only from looks that saw both lines). v5b: pose = the robot's odom pose
        (x, y, yaw) when the frame was TAKEN (cruise frames are 0.5-1 s old and the robot has moved and turned since);
        None = the pose now (still looks)."""
        if not lane.get("lane_ok") or lane.get("lane_width") is None or self.pos is None:
            return
        x, y, yaw = pose if pose is not None else (self.pos[0], self.pos[1], self.yaw)
        c = to_odom_at((x, y, yaw), (lane["x_ref"], lane["lane_offset"]))
        self.lane_o = (float(c[0]), float(c[1]), S.wrap(yaw + math.radians(lane["lane_heading_deg"])),
                       float(lane["lane_width"]))

    def on_arm(self, m):
        self.js.update(zip(m.name, m.position))

    def pulses(self):
        """current arm servos 1-5 in pulses (same conversion as the sim bridge / Hiwonder: 500 + rad / rad-per-pulse)"""
        if not all("joint%d" % i in self.js for i in range(1, 6)):
            return list(BOOT)
        return [500 + self.js["joint%d" % i] / S.RAD_PER_PULSE for i in range(1, 6)]

    def aim(self, point_R):
        """Point the wrist camera at point_R (base_link x, y, z) with gaze.py; keeps the gripper as it is."""
        cur = self.pulses()
        Pp = G.gaze_pose(list(point_R), cur)
        if Pp is None:
            return False
        dur = 0.3 + max(abs(a - b) for a, b in zip(Pp, cur)) / AIM_SPEED
        PK.Picker(self).send(Pp, None, dur)
        return True

    def stop(self):
        for _ in range(3):
            try:
                self.cmd.publish(Twist())
            except Exception as e:  # noqa: BLE001
                print("could not send the stop command:", e); return
            time.sleep(0.03)

    def wait(self, s):
        """v9: survey_lidar's wait (node clock), but a HELP call ends it (HelpCalled)"""
        t0 = self.now()
        while self.now() - t0 < s:
            check_help(self)
            time.sleep(0.01)

    def boot_pose(self, dur=1.2):
        PK.Picker(self).send(BOOT, GRIP_OPEN, dur)

    def frame(self, newer_than=None, timeout=10.0, stop_first=True):
        """(rgb msg, depth msg) with stamps within 0.1 s of each other and newer than newer_than (sim time)."""
        if stop_first:
            self.stop(); self.wait(SETTLE)
            newer_than = self.now()
            self.rgb = self.depth = None
        ts = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9  # noqa: E731
        tol = 0.05 if stop_first else 0.0                 # moving: strictly newer frames only
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            r, d = self.rgb, self.depth
            if r is not None and d is not None and self.cinfo is not None and abs(ts(r) - ts(d)) <= 0.1 and \
                    (newer_than is None or (ts(r) > newer_than - tol and ts(d) > newer_than - tol)):
                return r, d, ts(d)
            time.sleep(0.02)
        return None

    def process(self, r, d):
        """lane + cubes from one frame pair; None if no TF yet. The camera pose is taken at the frame's own time
        (the arm may be moving), else the latest."""
        try:
            try:
                tr = self.tfb.lookup_transform("base_footprint", d.header.frame_id, Time.from_msg(d.header.stamp))
            except Exception:  # noqa: BLE001
                tr = self.tfb.lookup_transform("base_footprint", d.header.frame_id, Time())
            to = self.tfb.lookup_transform("base_link", "base_footprint", Time())
        except Exception:  # noqa: BLE001
            return None
        T, _ = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation))
        T_out = quat_to_T(to.transform.translation, to.transform.rotation)
        K = np.array(self.cinfo.k, float).reshape(3, 3)
        rgb, dep = img_to_np(r), img_to_np(d)
        if VISION_STRIDE > 1:                             # v4: every 2nd pixel; K scaled to match
            s_ = VISION_STRIDE
            rgb, dep, K = rgb[::s_, ::s_], dep[::s_, ::s_], K.copy()
            K[0, 0] /= s_; K[1, 1] /= s_
            K[0, 2] = (K[0, 2] + 0.5) / s_ - 0.5; K[1, 2] = (K[1, 2] + 0.5) / s_ - 0.5
        self._last_T, self._last_T_out = T, T_out          # v4 recorder: camera pose of this frame
        lane = detect_lane(rgb, dep, K, T, d.encoding)
        w = lane.get("lane_width")                             # v12 r14 (2): learned lane width -> the width assumed for
        if lane.get("lane_ok") and w:                          # one-line looks (median of the two-line looks)
            hist = getattr(self, "w_hist", [])
            if len(hist) >= 3 and not getattr(self, "rescue_on", False) and abs(w - float(np.median(hist))) > LANE_W_DEV:
                lane["lane_ok"] = False                        # v12 r18 (3): a wrong pair of lines
                lane.setdefault("flags", []).append("lane width %.3f m is %.3f m from the learned %.3f m: rejected" % (
                    w, abs(w - float(np.median(hist))), float(np.median(hist))))
            else:
                self.w_hist = (hist + [float(w)])[-50:]
                LDM.LANE_W_NOM = float(np.median(self.w_hist))
        tx = lane.get("target_x")                          # v5b: a cross line near the START is the start line, not the target
        if tx is not None and TARGET_MIN > 0 and self.start_xy is not None:
            px, py, _ = self.pose_at(d.header.stamp.sec + d.header.stamp.nanosec * 1e-9)
            from_start = math.hypot(px - self.start_xy[0], py - self.start_xy[1]) + tx
            if from_start < TARGET_MIN:
                lane["target_x"] = None
                lane.setdefault("flags", []).append("cross line %.2f m ahead is %.2f m from the start (< %.1f): start "
                                                    "line, not the target" % (tx, from_start, TARGET_MIN))
        cubes, _ = find_blocks(dep, K, T, d.encoding, T_out_base=T_out, out_frame="base_link")   # v7: depth only
        cubes = not_cow(self, cubes, self.pose_at(d.header.stamp.sec + d.header.stamp.nanosec * 1e-9))   # v10 r8: first, or a
        cubes = sort_obstacles(self, cubes, self.pose_at(d.header.stamp.sec + d.header.stamp.nanosec * 1e-9))   # side-on cow is a "bar"
        return lane, cubes, T_out

    def look(self):
        """Stop, wait SETTLE, one fresh frame -> (lane, cubes in base_link, T_out). None if no frame / TF."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10.0:
            f = self.frame()
            if f is None:
                return None
            see_cow(self, f[0], f[1], "still look")          # v10 r8: before process(), which leaves the cow out
            res = self.process(f[0], f[1])
            if res is not None:
                self.remember_lane(res[0])
                self._last_look_raw = (f[2], f[0], f[1], getattr(self, "_last_T", None), getattr(self, "_last_T_out", None))
                return res
        return None


class Vision(threading.Thread):
    """v2: processes the newest camera frame in the background; latest = (stamp, pose at that time, (lane, cubes, T_out))"""
    def __init__(self, n):
        super().__init__(daemon=True)
        self.n, self.latest, self.on, self._last = n, None, False, None
        self.latest_raw = None                                # v4 recorder: (stamp, rgb msg, depth msg, T, T_out)

    def run(self):
        while True:
            if not self.on:
                time.sleep(0.02)
                continue
            f = self.n.frame(newer_than=self._last, timeout=0.2, stop_first=False)
            if f is None or (self._last is not None and f[2] <= self._last):
                continue
            self._last = f[2]
            try:
                res = self.n.process(f[0], f[1])
            except Exception as e:  # noqa: BLE001
                print("vision thread:", e)
                continue
            if res is not None:
                self.latest_raw = (f[2], f[0], f[1], getattr(self.n, "_last_T", None), getattr(self.n, "_last_T_out", None))
                self.latest = (f[2], self.n.pose_at(f[2]), res)

    def start_new(self):
        self.latest, self.on = None, True

    def stop_new(self):
        self.on = False


class Recorder(threading.Thread):
    """v4: writes snapshots (png + npz + a CSV line) in the background so the control loop never waits for the disk."""
    def __init__(self, n, folder):
        super().__init__(daemon=True)
        self.n, self.folder, self.q, self.k = n, folder, queue.Queue(maxsize=200), 0
        os.makedirs(folder, exist_ok=True)
        self.csv = open(os.path.join(folder, "snapshots.csv"), "w", newline="")
        self.w = csv.writer(self.csv)
        self.w.writerow(["k", "tag", "frame_t", "robot_odom_x", "robot_odom_y", "robot_odom_yaw_deg", "cube_color",
                         "cube_R_x", "cube_R_y", "cube_z", "cube_odom_x", "cube_odom_y", "base_err", "note"])

    def snap(self, tag, raw, pose, color=None, cube_R=None, cz=None, cube_o=None, err=None, note=""):
        if raw is None:
            return
        self.k += 1
        try:
            self.q.put_nowait((self.k, tag, raw, pose, color, cube_R, cz, cube_o, err, note))
        except queue.Full:
            pass

    def run(self):
        from estimate_once import save_png
        while True:
            k, tag, raw, pose, color, cube_R, cz, cube_o, err, note = self.q.get()
            try:
                stamp, r, d, T, T_out = raw
                rgb, dep = img_to_np(r), img_to_np(d)
                base = os.path.join(self.folder, "%03d_%s" % (k, tag))
                np.savez(base + ".npz", rgb=rgb, depth=dep, encoding=d.encoding,
                                    K=np.array(self.n.cinfo.k, float).reshape(3, 3),
                                    T=T if T is not None else np.full((4, 4), np.nan),
                                    T_out=T_out if T_out is not None else np.full((4, 4), np.nan),
                                    frame_t=stamp, robot_pose=np.array(pose if pose is not None else [np.nan] * 3, float),
                                    cube_R=np.array(cube_R if cube_R is not None else [np.nan] * 2, float),
                                    cube_z=np.nan if cz is None else cz,
                                    cube_odom=np.array(cube_o if cube_o is not None else [np.nan] * 2, float),
                                    note=note)
                if tag in ("live", "live_backup", "live_lost", "grab", "handoff"):   # (cuts CPU next to the vision)
                    save_png(base + ".png", rgb)   # img_to_np already gives RGB
                f3 = lambda v: "" if v is None else round(float(v), 4)  # noqa: E731
                pz = pose if pose is not None else (None, None, None)
                self.w.writerow([k, tag, round(stamp, 3), f3(pz[0]), f3(pz[1]),
                                 "" if pz[2] is None else round(math.degrees(pz[2]), 1), color or "",
                                 f3(cube_R[0] if cube_R is not None else None), f3(cube_R[1] if cube_R is not None else None),
                                 f3(cz), f3(cube_o[0] if cube_o is not None else None),
                                 f3(cube_o[1] if cube_o is not None else None), f3(err), note])
                self.csv.flush()
            except Exception as e:  # noqa: BLE001
                print("recorder:", e, flush=True)

    def drain(self, timeout=5.0):
        t0 = time.time()
        while not self.q.empty() and time.time() - t0 < timeout:
            time.sleep(0.05)
        time.sleep(0.3)


def rec(n, tag, **kw):
    """v4: snapshot of the newest vision frame (no-op without --rec)"""
    R = getattr(n, "rec", None)
    if R is not None:
        raw = kw.pop("raw", None) or n.vision.latest_raw
        R.snap(tag, raw, kw.pop("pose", None), **kw)


def read_arm(n):
    """v4, --real: servos 1-5 real pulses (position + temperature only; never voltage / torque). None if no reader."""
    rd = getattr(n, "reader", None)
    if rd is None:
        return None
    out = []
    for sid in (1, 2, 3, 4, 5):
        try:
            p, _ = rd.read(sid, tries=1)
        except Exception:  # noqa: BLE001
            p = None
        out.append(p)
    return out


def goal_for(n, target_robot, at_robot, dyaw=0.0):
    """Odom goal pose that brings a point now at target_robot (robot frame) to at_robot, turning by dyaw."""
    p_o = P.to_odom(n, target_robot)
    yaw = S.wrap(n.yaw + dyaw)
    c, s = math.cos(yaw), math.sin(yaw)
    return p_o[0] - (c * at_robot[0] - s * at_robot[1]), p_o[1] - (s * at_robot[0] + c * at_robot[1]), yaw


def lane_limit(n):
    """largest allowed |offset| of the robot centre from the lane centre so the body stays inside the lane"""
    w = n.lane_o[3] if n.lane_o else LDM.LANE_W_NOM
    return max(0.0, w / 2 - TAPE_HALF - HALF_W - LANE_MARGIN)


def lane_coords(n, x, y):
    """odom point -> (along, lateral) in the remembered lane frame"""
    cx, cy, cyaw, _ = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    dx, dy = x - cx, y - cy
    return c * dx + s * dy, -s * dx + c * dy


def clamp(n, gx, gy, gyaw, lim_extra=0.0):
    """keep a goal pose inside the lane band, parallel to the lane. Returns (gx, gy, gyaw, clamped?)
    v10 r14: lim_extra widens the band (the put-down slide, PLACE_SHIFT)"""
    if n.lane_o is None:
        return gx, gy, gyaw, False
    cx, cy, cyaw, _ = n.lane_o
    a, lat = lane_coords(n, gx, gy)
    lim = lane_limit(n) + lim_extra
    lat2 = max(-lim, min(lim, lat))
    c, s = math.cos(cyaw), math.sin(cyaw)
    return cx + c * a - s * lat2, cy + s * a + c * lat2, cyaw, abs(lat2 - lat) > 1e-4


def gap(n, gx, gy, gyaw):
    """distance from the robot to the CLAMPED goal (nothing moves). Returns (distance, clamped?)"""
    gx, gy, _, clamped = clamp(n, gx, gy, gyaw)
    return math.hypot(gx - n.pos[0], gy - n.pos[1]), clamped


def lane_to_odom(n, a, lat):
    cx, cy, cyaw, _ = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    return cx + c * a - s * lat, cy + s * a + c * lat


def _seg_dist(p, ob):
    """v10: distance from point p (odom) to an obstacle's long-side segment"""
    (x1, y1), (x2, y2) = ob["p1"], ob["p2"]
    dx, dy = x2 - x1, y2 - y1
    k = 0.0 if dx * dx + dy * dy < 1e-12 else max(0.0, min(1.0, ((p[0] - x1) * dx + (p[1] - y1) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - x1 - k * dx, p[1] - y1 - k * dy)


def on_obstacle(n, p):
    """v10: the known obstacle the odom point p belongs to, or None"""
    for ob in getattr(n, "obstacles", []):
        if _seg_dist(p, ob) < ob["r"] + OBST_MATCH:
            return ob
    return None


def add_obstacle(n, c_o, length, width, head_o_deg, why):
    """v10: record an obstacle (centre c_o in odom, long side `length` along head_o_deg, `width`). A known one nearby is
    updated instead (kept at the longest reading). Returns True if it is new."""
    a = math.radians(head_o_deg or 0.0)
    ux, uy = math.cos(a) * length / 2, math.sin(a) * length / 2
    new = dict(p1=(c_o[0] - ux, c_o[1] - uy), p2=(c_o[0] + ux, c_o[1] + uy), L=float(length), r=max(width, 0.02) / 2, why=why)
    for ob in n.obstacles:
        if _seg_dist(c_o, ob) < 0.08:
            if length > ob["L"] and not ob.get("checked"):    # v11 r3 (2): a full-resolution check is not overwritten
                old = ob["L"]
                ob.update(p1=new["p1"], p2=new["p2"], L=new["L"], r=max(ob["r"], new["r"]))
                if length - old >= 0.005:                     # v11 r3 (2): the log says so, the label follows
                    ob["why"] = "%.0f x %.0f mm" % (1000 * length, 1000 * width)
                    mk = getattr(n, "mark", None)
                    msg = "OBSTACLE updated: now %s (was %.0f mm long), a longer view" % (ob["why"], 1000 * old)
                    mk("OBSTACLE", msg) if mk else print("[OBSTACLE] " + msg, flush=True)
            return False
    n.obstacles.append(new)
    gone = ""
    for i, q in enumerate(getattr(n, "survey_lane_o", [])):   # a survey count that included it goes down by one
        if _seg_dist(q, new) < new["r"] + 0.08:
            n.survey_lane_o.pop(i)
            n.goal_minus = getattr(n, "goal_minus", 0) + 1
            new["minus"] = True                               # v11 r9 (1): given back if the bar is forgotten
            gone = " | the survey had counted it as debris: one block fewer to clear"
            break
    al, lat = lane_coords(n, c_o[0], c_o[1]) if n.lane_o is not None else (float("nan"), float("nan"))
    msg = "OBSTACLE (%s): %.0f x %.0f mm at %.2f m along the lane, %+.2f m across - not debris, the robot goes around it%s" % (
        why, 1000 * length, 1000 * width, al, lat, gone)
    mk = getattr(n, "mark", None)
    mk("OBSTACLE", msg) if mk else print("[OBSTACLE] " + msg, flush=True)
    return True


def ik_tip(picker, p, *a):
    """v11 r5 (3): picker.ik for a FINGERTIP target: the DH tool point the IK solves for lies TIP_Z_CORR above the
    fingertips of the robot model, so the target is raised by that much"""
    return picker.ik([p[0], p[1], p[2] + TIP_Z_CORR], *a)


def on_body(pos_R, margin):
    """v11 r5 (2): is the base_link point inside the robot's outline grown by margin?"""
    return -BODY_BACK - margin < pos_R[0] < P.FRONT + margin and abs(pos_R[1]) < HALF_W + margin


def obst_box(n, ob, margin=None):
    """v11 r3: the box (a_lo, a_hi, l_lo, l_hi) in lane coordinates the robot CENTRE must stay out of for obstacle ob:
    the obstacle grown by the robot's outline + OBST_MARGIN (the same box detour_goal uses); r4: or + `margin`"""
    m = OBST_MARGIN if margin is None else margin
    (a1, l1), (a2, l2) = lane_coords(n, *ob["p1"]), lane_coords(n, *ob["p2"])
    return (min(a1, a2) - ob["r"] - P.FRONT - m, max(a1, a2) + ob["r"] + BODY_BACK + m,
            min(l1, l2) - ob["r"] - HALF_W - m, max(l1, l2) + ob["r"] + HALF_W + m)


def bar_check(n, ob, cz, mark):
    """v11 r3 (1): aim the camera at a remembered bar, one still look, block_find on it at FULL resolution; a whole
    view replaces the bar's length, ends and direction. One try per bar (ob['checked'])."""
    ob["checked"] = True
    c_o = (0.5 * (ob["p1"][0] + ob["p2"][0]), 0.5 * (ob["p1"][1] + ob["p2"][1]))
    c_R = P.to_robot(n, c_o)
    if not n.aim((c_R[0], c_R[1], cz)):
        mark("OBSTACLE", "bar check: no camera pose toward the bar at (%.2f, %+.2f) base_link: kept %s" % (c_R[0], c_R[1], ob["why"]))
        return
    r = n.look()
    raw = getattr(n, "_last_look_raw", None)
    if not r or raw is None or raw[3] is None:
        mark("OBSTACLE", "bar check: no frame: kept %s" % ob["why"])
        return
    stamp, _rmsg, dmsg, T, T_out = raw
    K = np.array(n.cinfo.k, float).reshape(3, 3)
    t0 = time.monotonic()
    cubes, _ = find_blocks(img_to_np(dmsg), K, T, dmsg.encoding, T_out_base=T_out, out_frame="base_link")   # full resolution
    dt = time.monotonic() - t0
    pose = n.pose_at(stamp)
    best = None
    for c in cubes:
        o = to_odom_at(pose, c["pos"][:2])
        if _seg_dist(o, ob) < 0.04 and c["width"] <= OBST_MAX_W and c["length"] >= 0.05 and (
                best is None or c["length"] > best[1]["length"]):
            best = (o, c)
    rec(n, "bar_check", raw=raw, pose=pose, color="bar", cube_R=None if best is None else best[1]["pos"][:2],
        cube_o=None if best is None else best[0], note="bar check (full resolution)")
    if best is None:                                          # v11 r9 (1): not there -> forgotten
        if ob in n.obstacles:                                 # in place: the vision thread uses the same list
            n.obstacles.remove(ob)
        back = ""
        if ob.get("minus"):
            n.goal_minus = getattr(n, "goal_minus", 0) - 1
            back = " | the survey count gets its block back"
        mark("OBSTACLE", "bar check: no bar found near (%.2f, %+.2f) base_link in the full-resolution look (%.1f s): %s not "
             "there anymore: forgotten%s" % (c_R[0], c_R[1], dt, ob["why"], back))
        return
    o, c = best
    if c.get("edge"):
        mark("OBSTACLE", "bar check: the bar is cut off at the view's edge (%.0f mm seen): kept %s" % (1000 * c["length"], ob["why"]))
        return
    old = ob["L"]
    a = math.radians((c.get("heading_out_deg") or 0.0) + math.degrees(pose[2]))
    ux, uy = math.cos(a) * c["length"] / 2, math.sin(a) * c["length"] / 2
    ob.update(p1=(o[0] - ux, o[1] - uy), p2=(o[0] + ux, o[1] + uy), L=float(c["length"]), r=max(c["width"], 0.02) / 2,
              why="%.0f x %.0f mm" % (1000 * c["length"], 1000 * c["width"]))
    al, lat = lane_coords(n, o[0], o[1]) if n.lane_o is not None else (float("nan"), float("nan"))
    mark("OBSTACLE", "bar checked (full-resolution still look, %.1f s): %s, centre %.2f m along the lane, %+.2f m across "
         "(was %.0f mm long)" % (dt, ob["why"], al, lat, 1000 * old))


def sort_obstacles(n, cubes, pose):
    """v10: of one frame's detections (base_link; `pose` = robot odom pose at the frame), register the long ones lying
    in the lane as obstacles and return the others that are not on a known obstacle"""
    if getattr(n, "obstacles", None) is None:
        return cubes
    keep = []
    for c in cubes:
        if on_body(c["pos"], BODY_SELF_MARGIN):            # v11 r5 (2): the robot's own front / jaws, not an object
            continue
        o = to_odom_at(pose, c["pos"][:2])
        bar = c["length"] >= OBST_LEN and c["width"] <= OBST_MAX_W   # r2: long AND narrow
        if bar and n.lane_o is not None and abs(lane_coords(n, o[0], o[1])[1]) < n.lane_o[3] / 2 + 0.02:
            add_obstacle(n, o, c["length"], c["width"], (c.get("heading_out_deg") or 0.0) + math.degrees(pose[2]),
                         "%.0f x %.0f mm" % (1000 * c["length"], 1000 * c["width"]))
        if max(c["length"], c["width"]) > V9_SIZE_MAX and not bar:   # r2: dropped, as v9's block_find did
            continue
        if on_obstacle(n, o) is None:
            keep.append(c)
    return keep


def _seg_hits_box(p, q, box):
    """v10: does the segment p -> q (lane coordinates) enter the box (a_lo, a_hi, l_lo, l_hi)? (Liang-Barsky)"""
    (x0, y0), (x1, y1) = p, q
    t0, t1 = 0.0, 1.0
    for pp, qq in ((-(x1 - x0), x0 - box[0]), (x1 - x0, box[1] - x0), (-(y1 - y0), y0 - box[2]), (y1 - y0, box[3] - y0)):
        if abs(pp) < 1e-12:
            if qq < 0:
                return False
        else:
            t = qq / pp
            if pp < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
    return True


def detour_goal(n, gx, gy):
    """v10 GOING AROUND (header, v10 item 2): the point (odom) to drive toward now instead of the goal (gx, gy), and
    (side, lateral, obstacle) if that is a detour, else None. Lane coordinates: a = along, l = across (left +).
    Each obstacle becomes a box the robot CENTRE must stay out of: the obstacle grown by the robot's outline (park_table
    FRONT ahead, BODY_BACK behind, HALF_W to each side) + OBST_MARGIN. Blocked = the straight centre path enters a box."""
    obs = getattr(n, "obstacles", None)
    if not obs or n.lane_o is None:
        return gx, gy, None
    ar, lr = lane_coords(n, *n.pos)
    ag, lg = lane_coords(n, gx, gy)
    hit, side_first = None, None
    for ob in obs:
        (a1, l1), (a2, l2) = lane_coords(n, *ob["p1"]), lane_coords(n, *ob["p2"])
        box = (min(a1, a2) - ob["r"] - P.FRONT - OBST_MARGIN, max(a1, a2) + ob["r"] + BODY_BACK + OBST_MARGIN,
               min(l1, l2) - ob["r"] - HALF_W - OBST_MARGIN, max(l1, l2) + ob["r"] + HALF_W + OBST_MARGIN)
        if box[0] < ag < box[1] and box[2] < lg < box[3]:
            if abs(lr - lg) > 0.005 and _seg_hits_box((ar, lr), (ag, lg), obst_box(n, ob, BAR_SIDE_MARGIN)):
                side_first = ob                               # v11 r4 (3): the straight path would touch it
            continue                                          # the goal itself is beside it (v10: straight)
        if _seg_hits_box((ar, lr), (ag, lg), box):
            d = 0.0 if box[0] <= ar <= box[1] else min(abs(box[0] - ar), abs(box[1] - ar))
            if hit is None or d < hit[0]:
                hit = (d, box, ob)
        else:
            ob.pop("side", None)                              # passed: the side is chosen afresh next time
    if hit is None:
        if side_first is not None:                            # v11 r4 (3): slide to the goal's lateral first, then along
            wx, wy = lane_to_odom(n, ar, lg)
            return wx, wy, (1.0 if lg > lr else -1.0, lg, side_first)
        return gx, gy, None
    _, box, ob = hit
    if "side" not in ob:                                      # left (+) or right (-): inside the lane if only one fits,
        lim = lane_limit(n)                                   # else the one that needs less sliding
        inside = [sd for sd, v in ((1.0, box[3]), (-1.0, box[2])) if abs(v) <= lim]
        ob["side"] = inside[0] if len(inside) == 1 else (1.0 if abs(box[3] - lr) <= abs(lr - box[2]) else -1.0)
    side = ob["side"]
    s_lat = box[3] + 0.01 if side > 0 else box[2] - 0.01
    if abs(s_lat) > lane_limit(n) + 1e-3:                     # SY (TASK_231 D): the user's rule - the body never leaves the
        if not ob.get("refused"):                             # lane: no detour that needs more than lane_limit; the caller
            ob["refused"] = True                              # stops instead (side 0.0 = refused)
            msg = "DETOUR refused: body would leave the lane (obstacle %s; going round on the %s needs the robot centre at %+.2f m, " \
                  "lane limit %.2f m)" % (ob["why"], "left" if side > 0 else "right", s_lat, lane_limit(n))
            mk = getattr(n, "mark", None)
            mk("DETOUR", msg) if mk else print("[DETOUR  ] " + msg, flush=True)
        return n.pos[0], n.pos[1], (0.0, s_lat, ob)
    beside = lr >= box[3] - 0.005 if side > 0 else lr <= box[2] + 0.005
    wa = (box[1] + 0.02 if ag > ar else box[0] - 0.02) if beside else ar   # slide sideways first, then drive past
    wx, wy = lane_to_odom(n, wa, s_lat)
    return wx, wy, (side, s_lat, ob)


def note_detour(n, det):
    """v10: one log line when a detour around an obstacle starts"""
    if det is None:
        return
    side, s_lat, ob = det
    if side == 0.0:                                           # SY (TASK_231 D): refused, already logged by detour_goal
        return
    if ob.get("told") != side:
        ob["told"] = side
        half = n.lane_o[3] / 2 if n.lane_o is not None else float("nan")
        msg = "obstacle (%s) in the way: going around on the %s, robot centre %+.2f m from the lane centre%s" % (
            ob["why"], "left" if side > 0 else "right", s_lat,
            " (body %.2f m outside the line)" % (abs(s_lat) + HALF_W - half) if abs(s_lat) + HALF_W > half else " (inside the lane)")
        mk = getattr(n, "mark", None)
        mk("DETOUR", msg) if mk else print("[DETOUR  ] " + msg, flush=True)


# ---------------------------------------------------------------------------------------------------------------------
# SY (TASK_231 A/B/C): OBJECT MEMORY, RETRY ONCE, CAMERA FIRST.
# Every in-lane object seen (survey + every still LOOK + a cruise hand-off) is one entry: odom position (shown as along /
# across the CURRENT lane: the lane's reference point moves with every look, an odom point does not), colour, z, size,
# status pending / retry1 / done / skipped / gone / obstacle, tries (0 or 1), failure kind, first wrist pulse.
# The mission picks the open entry (pending / retry1) lowest along the lane first (behind / beside the robot included),
# a failed object gets exactly ONE retry, and before a retry or a remembered object the camera locates it again.
SY_MEM = True          # SY: on by default; --no-memory = sy2 behaviour (frame-only targets, no retry, no MEMORY lines)
MEM_MERGE = 0.070      # m, (v12 r18: 0.030 -> 0.070) SY: detections closer than this along AND across the lane = the same object (TASK_231)
MEM_SEEN = 0.06        # m, SY: a pending object counts as seen in a still look if a detection is this close (choice)
MEM_SKIP_GATE = 0.06   # m, SY: a detection this close to a skipped object IS that object: never a target again (choice)
MEM_GONE_R = 0.60      # m, SY: a pending object in view, closer than this and not seen in a still look -> gone (TASK_231)
MEM_VIEW_XMIN = 0.25   # m, SY: "in view" starts this far ahead of base_link (choice: nearest still-LOOK block 0.23 m, run 17:46)
MEM_FOV_K = 0.8        # SY: share of the camera's half field of view counted as "in view" (choice)
MEM_HIDE = 0.04        # m, SY: a nearer detection within this (sideways, at its range) hides an object: it stays pending
MEM_LOOKS = 3          # SY (C): aimed still looks before a retry / a remembered object (TASK_231)
RESCAN_GONE = 2        # v11 r10 (1): this many objects marked gone in one still look -> rescan
RESCAN_GATE = 0.08     # m, v11 r10 (1): in a rescan, a detection this close to a remembered entry is that entry
RESCAN_NEAR = ((0.10, 0.25), (0.22, 0.17), (0.25, 0.0), (0.22, -0.17), (0.10, -0.25))   # v12 r17: floor points (base_link) of
                       # the rescan's near looks, from beside-left over the front to beside-right
RESCAN_CLEAR_R = 1.0   # m, v11 r10 (1): a pending entry in the rescan frame closer than this and not seen -> gone (choice)
DOWN_MIN_SHARE = 0.6   # v11 r10 (3): a straight-down length below this share of the longest whole view -> ignored
MEM_RELOC_GATE = 0.10  # m, SY (C): in those looks, the same-colour detection nearest the remembered spot within this = it
MEM_SEE_X = 0.12       # m, SY: an object less than this ahead of base_link (or behind) -> drive back first, then look
MEM_BACK_X = 0.40      # m, SY: ... back along the lane centre until it lies this far ahead
MEM_SWEEP = 0.03       # m, SY: margin around the body when checking the back-drive path for remembered objects
RETRY_UP = 0.003       # m, SY (B): fingertips this much higher on the retry after BLOCKED (TASK_231)
RETRY_TURN = 375       # pulses, SY (B): 90 deg wrist turn on the retry after BLOCKED (= the re-grip's 90 deg, 0.24 deg/pulse)
RETRY_PLAN = {"no_touch": "same wrist, position re-localised by the camera",
              "blocked": "wrist turned 90 deg (jaws across the other side) and fingertips +3 mm, position re-localised",
              "no_press": "same wrist, hold limit unchanged, position re-localised",
              "lost_carry": "position re-localised around the pick spot, same wrist",
              "dropped": "wrist and position re-found by the camera (the block fell: it may lie turned)",   # v11 r1 (1)
              "other": "position re-localised, same wrist"}


def mem_list(n):
    """SY: the memory (created on first use)"""
    if getattr(n, "mem", None) is None:
        n.mem = []
    return n.mem


def mem_lane(n, e):
    """SY: (along, across) of an entry in the CURRENT lane frame"""
    if n.lane_o is None:
        return float("nan"), float("nan")
    return lane_coords(n, e["o"][0], e["o"][1])


def mem_open(n):
    """SY: entries still to be handled (pending or waiting for their retry)"""
    return [e for e in mem_list(n) if e["status"] in ("pending", "retry1")]


def mem_count(n, status):
    return sum(1 for e in mem_list(n) if e["status"] == status)


def mem_log(n, mark, why):
    """SY (A): one MEMORY line at every decision"""
    mark("MEMORY", "MEMORY: %d pending / %d done / %d skipped (%d of the pending waiting for their retry, %d gone) | %s" % (
        len(mem_open(n)), mem_count(n, "done"), mem_count(n, "skipped"), mem_count(n, "retry1"), mem_count(n, "gone"), why))


def mem_add(n, o, color, cz, size, src):
    """SY (A): one in-lane detection (odom o) into the memory. Near a skipped / obstacle entry (MEM_SKIP_GATE) = that
    entry (no new target); closer than MEM_MERGE along AND across to an open or gone entry = that entry (position
    updated; gone -> pending again); a done entry is never matched (its object was put down outside the lane).
    Otherwise a new pending entry. Returns the entry."""
    L = mem_list(n)
    a, c = lane_coords(n, o[0], o[1]) if n.lane_o is not None else (o[0], o[1])
    for e in L:
        if e["status"] in ("skipped", "obstacle") and math.hypot(e["o"][0] - o[0], e["o"][1] - o[1]) < MEM_SKIP_GATE:
            return e
    best = None
    for e in L:
        if e["status"] not in ("pending", "retry1", "gone"):
            continue
        ea, ec = lane_coords(n, *e["o"]) if n.lane_o is not None else e["o"]
        da, dc = abs(ea - a), abs(ec - c)
        if da < MEM_MERGE and dc < MEM_MERGE and (best is None or da + dc < best[0]):
            best = (da + dc, e)
    if best is not None:
        e = best[1]
        e["o"], e["cz"], e["seen"] = (float(o[0]), float(o[1])), cz, e["seen"] + 1
        if size:
            e["size"] = size
        if e["status"] == "gone":
            e["status"], e["reason"] = "pending", ""
        e["look"] = getattr(n, "mem_look_id", 0)
        return e
    e = dict(id=len(L) + 1, o=(float(o[0]), float(o[1])), color=color, cz=cz, size=size, status="pending", tries=0,
             reason="", kind=None, q5=None, src=src, seen=1, look=getattr(n, "mem_look_id", 0))
    L.append(e)
    return e


def mem_half_fov(n):
    """SY: half the camera's horizontal field of view (rad) from camera_info, or None"""
    ci = getattr(n, "cinfo", None)
    try:
        return math.atan2(ci.width / 2.0, float(ci.k[0]))
    except Exception:  # noqa: BLE001
        return None


def near_pile(n, o):
    """v12 r18 (1): is odom point o within PILE_SKIP of a spot where the clearing put a block down (n.placed_o)?"""
    return any(math.hypot(o[0] - p[0], o[1] - p[1]) < PILE_SKIP for p in getattr(n, "placed_o", None) or [])


def mem_feed(n, cubes, mark, src="look"):
    """SY (A): the detections (base_link, robot pose NOW) of a STILL look into the memory, then the gone check: a pending
    entry inside the view, closer than MEM_GONE_R, with no detection near it and not hidden behind a nearer detection
    -> gone. Only detections inside the lane (|across| < half the lane width, as the survey) and not on an obstacle."""
    if n.lane_o is None or n.pos is None:
        return []
    n.mem_look_id = getattr(n, "mem_look_id", 0) + 1
    half = n.lane_o[3] / 2
    seen = []
    for c in cubes:
        o = P.to_odom(n, c["pos"][:2])
        if abs(lane_coords(n, o[0], o[1])[1]) >= half or on_obstacle(n, o) is not None or near_pile(n, o):   # v12 r18 (1)
            continue
        seen.append(mem_add(n, o, c["color"], c["pos"][2], max(c.get("length") or 0.0, c.get("width") or 0.0), src))
    fov = mem_half_fov(n)
    if fov is None:
        return seen
    dets = [(float(c["pos"][0]), float(c["pos"][1])) for c in cubes]
    n_gone = 0                                                # v11 r10 (1)
    for e in mem_list(n):
        if e["status"] != "pending" or any(e is s for s in seen):
            continue
        R = P.to_robot(n, e["o"])
        rng, ang = math.hypot(R[0], R[1]), math.atan2(R[1], R[0])
        if not (R[0] > MEM_VIEW_XMIN and rng < MEM_GONE_R and abs(ang) < MEM_FOV_K * fov):
            continue
        if any(math.hypot(d[0] - R[0], d[1] - R[1]) < MEM_SEEN for d in dets):
            continue                                          # seen, a little off: stays pending
        if any(math.hypot(*d) < rng - 0.01 and abs(math.atan2(d[1], d[0]) - ang) < math.atan2(MEM_HIDE, math.hypot(*d))
               for d in dets):
            continue                                          # behind another object: stays pending
        a_, c_ = mem_lane(n, e)
        e["status"], e["reason"] = "gone", "not seen although in view %.2f m ahead" % rng
        mark("MEMORY", "object %d at (%.2f, %+.2f) not seen although in view %.2f m ahead: gone" % (e["id"], a_, c_, rng))
        n_gone += 1
    if n_gone >= RESCAN_GONE:                                 # v11 r10 (1)
        n.rescan_why = "%d objects gone in one look" % n_gone
    return seen


def mem_unskipped(n, cubes, pose=None):
    """SY (A): the detections (base_link; pose = robot odom pose of the frame, None = now) that are NOT a skipped /
    obstacle entry -> pick_cube never chooses a skipped object again"""
    bad = [e["o"] for e in mem_list(n) if e["status"] in ("skipped", "obstacle")]
    if not bad:
        return cubes
    keep = []
    for c in cubes:
        o = to_odom_at(pose, c["pos"][:2]) if pose is not None else P.to_odom(n, c["pos"][:2])
        if all(math.hypot(o[0] - b[0], o[1] - b[1]) >= MEM_SKIP_GATE for b in bad):
            keep.append(c)
    return keep


def mem_next(n):
    """SY (A): the next object: an entry waiting for its retry first (the robot is still next to it), else the open entry
    lowest along the lane (behind / beside the robot before anything ahead; same line 0.4 / 0.5 / 0.6 -> in that order)"""
    op = mem_open(n)
    if not op:
        return None
    r = [e for e in op if e["status"] == "retry1"]
    return min(r or op, key=lambda e: mem_lane(n, e)[0])


def mem_dedupe(n, e):
    """SY: after the camera moved entry e, another open entry within MEM_MERGE of it is the same object"""
    a, c = mem_lane(n, e)
    for q in mem_open(n):
        if q is not e:
            qa, qc = mem_lane(n, q)
            if abs(qa - a) < MEM_MERGE and abs(qc - c) < MEM_MERGE:
                q["status"], q["reason"] = "gone", "merged into object %d" % e["id"]


def fail_kind(reason):
    """SY (B): track_pick's failure text (n.sy_fail) -> retry kind"""
    r = (reason or "").lower()
    if "blocked" in r:
        return "blocked"
    if "dropped" in r:                                        # v11 r1 (1)
        return "dropped"
    if "no press" in r:
        return "no_press"
    if "no touch" in r:
        return "no_touch"
    if "carry" in r:
        return "lost_carry"
    return "other"


def retry_dz(kind):
    """SY (B): fingertip lift (m) for the retry"""
    return RETRY_UP if kind == "blocked" else 0.0


def retry_q5(kind, q5_now, q5_first):
    """SY (B): wrist pulse for the retry (None = as computed now). BLOCKED -> 90 deg round from the grip computed now;
    the other kinds -> the first try's wrist (same wrist)."""
    if kind == "blocked":
        return q5_now + (RETRY_TURN if q5_now < 500 else -RETRY_TURN)
    if kind == "dropped":                                     # v11 r1 (1): the wrist as computed now
        return None
    if kind is not None and q5_first is not None:
        return q5_first
    return None


def mem_fail(n, e, reason, mark, final=False):
    """SY (B): a failed pick of entry e. First failure -> retry1 (ONE retry); after the retry, or final (not found /
    no way back) -> skipped. Returns "lost" (the main loop looks again)."""
    a_, c_ = mem_lane(n, e)
    if final or e["tries"] >= 1:
        e["status"], e["reason"] = "skipped", reason
        if reason == "not found":                             # v11 r10 (1)
            n.rescan_why = "object %d not found" % e["id"]
        if e["tries"] >= 1:
            mark("MEMORY", "SKIPPED object at (%.2f, %+.2f) after 1 retry: %s" % (a_, c_, reason))
        else:
            mark("MEMORY", "SKIPPED object at (%.2f, %+.2f) (%s)" % (a_, c_, reason))
        mem_log(n, mark, "object %d skipped" % e["id"])
        return "lost"
    kind = fail_kind(reason)
    e["tries"], e["status"], e["kind"], e["reason"] = 1, "retry1", kind, reason
    mark("MEMORY", "object %d at (%.2f, %+.2f): %s -> ONE retry (%s), camera first" % (e["id"], a_, c_, reason, RETRY_PLAN[kind]))
    mem_log(n, mark, "object %d waits for its retry" % e["id"])
    return "lost"


def sy_relocate(n, e, mark, why):
    """SY (C) CAMERA FIRST: wheels stopped, up to MEM_LOOKS aimed still looks at the remembered spot; the nearest
    same-colour floor detection within MEM_RELOC_GATE moves the entry there. No grasp motion before. True = found."""
    n.stop()
    for k in range(MEM_LOOKS):
        R = P.to_robot(n, e["o"])
        aimed = n.aim((R[0], R[1], e["cz"]))
        r = n.look() if aimed else None
        c = match_gate(r[1], e["color"], R, MEM_RELOC_GATE) if r else None
        if c is not None:
            o = P.to_odom(n, c["pos"][:2])
            mark("MEMORY", "camera first (%s): aimed still look %d/%d found object %d at (%.3f, %+.3f) base_link, %.0f mm "
                 "from the remembered spot" % (why, k + 1, MEM_LOOKS, e["id"], c["pos"][0], c["pos"][1],
                                               1000 * math.hypot(c["pos"][0] - R[0], c["pos"][1] - R[1])))
            e["o"], e["cz"], e["look"] = (float(o[0]), float(o[1])), c["pos"][2], -1
            mem_dedupe(n, e)
            return True
        mark("MEMORY", "camera first (%s): aimed still look %d/%d: object %d not seen near (%.3f, %+.3f) base_link%s" % (
            why, k + 1, MEM_LOOKS, e["id"], R[0], R[1], "" if aimed else " (no gaze pose: camera not aimed)"))
    return False


def sy_back(n, e, mark):
    """SY (A): an object behind / beside the robot (less than MEM_SEE_X ahead): drive back along the lane CENTRE (drive()
    keeps the goal inside the lane band) until it lies MEM_BACK_X ahead. False (no motion) if another remembered
    object (open or skipped) lies in the band the body sweeps on the way."""
    R = P.to_robot(n, e["o"])
    if R[0] >= MEM_SEE_X:
        return True
    if n.lane_o is None:
        return False
    ae, _ = mem_lane(n, e)
    ar, lr = lane_coords(n, *n.pos)
    ga = ae - MEM_BACK_X
    lo_a, hi_a = min(ga, ar) - BODY_BACK - MEM_SWEEP, max(ga, ar) + P.FRONT + MEM_SWEEP
    lo_c, hi_c = min(lr, 0.0) - HALF_W - MEM_SWEEP, max(lr, 0.0) + HALF_W + MEM_SWEEP
    for q in mem_list(n):
        if q is e or q["status"] not in ("pending", "retry1", "skipped"):
            continue
        qa, qc = mem_lane(n, q)
        if lo_a < qa < hi_a and lo_c < qc < hi_c:
            mark("MEMORY", "back-drive refused for object %d: object %d at (%.2f, %+.2f) lies in the path of the body" % (
                e["id"], q["id"], qa, qc))
            return False
    gx, gy = lane_to_odom(n, ga, 0.0)
    mark("MEMORY", "object %d is %.2f m ahead of base_link (behind / beside the robot): driving back %.2f m along the lane "
         "centre first" % (e["id"], R[0], ar - ga))
    drive(n, gx, gy, n.lane_o[2], slow=True)
    return True


def sy_visit(n, picker, e, placed_o, mark):
    """SY (A/C): handle a REMEMBERED object or its retry: back-drive if it is behind / beside the robot, CAMERA FIRST (up
    to MEM_LOOKS aimed still looks; skipped if not found), then the normal approach + pick + place. An object seen in
    the still LOOK just made needs no extra looks. Returns True (placed) / False (abort) / "lost"."""
    a_, c_ = mem_lane(n, e)
    why = "retry after %s" % e["reason"] if e["status"] == "retry1" else "remembered object"
    fresh = e["status"] == "pending" and e.get("look") == getattr(n, "mem_look_id", 0) and P.to_robot(n, e["o"])[0] >= MEM_SEE_X
    mem_log(n, mark, "next: object %d at (%.2f, %+.2f), %s%s" % (e["id"], a_, c_, why, " (seen in this LOOK)" if fresh else ""))
    if fresh:
        return sy_handle(n, picker, e["color"], e["o"], e["cz"], placed_o, mark, e=e)
    if not sy_back(n, e, mark):
        return mem_fail(n, e, "no free way back to it", mark, final=True)
    if not sy_relocate(n, e, mark, why):
        return mem_fail(n, e, "not found", mark, final=True)
    return sy_handle(n, picker, e["color"], e["o"], e["cz"], placed_o, mark, e=e)


def sy_handle(n, picker, color, cube_o, cz, placed_o, mark, e=None):
    """SY (A/B): handle_cube() with the memory around it. e None (cruise hand-off / frame target): the entry is found or
    made; a skipped one is not picked again, one waiting for its retry goes through sy_visit (camera first).
    Returns as handle_cube: True (placed) / False (abort) / "lost" (look again)."""
    if not SY_MEM:
        return handle_cube(n, picker, color, cube_o, cz, placed_o, mark)
    if e is None:
        e = mem_add(n, cube_o, color, cz, None, "hand-off")
        if e["status"] in ("skipped", "obstacle"):
            a_, c_ = mem_lane(n, e)
            mark("MEMORY", "object at (%.2f, %+.2f) was %s: not picked again" % (a_, c_, e["status"]))
            return "lost"
        if e["status"] == "retry1":
            return sy_visit(n, picker, e, placed_o, mark)
    n.sy_retry = e["kind"] if e["status"] == "retry1" else None
    n.sy_q5 = e["q5"]
    n.sy_fail, n.sy_carry_np, n.sy_q5_used = None, False, None
    pick_o = (float(cube_o[0]), float(cube_o[1]))
    try:
        hc = handle_cube(n, picker, color, cube_o, cz, placed_o, mark)
    finally:
        n.sy_retry = None
    if e["q5"] is None and n.sy_q5_used is not None:
        e["q5"] = n.sy_q5_used                                # the first try's wrist, for a "same wrist" retry
    if hc is False:
        return False
    if hc is True and n.sy_carry_np:                          # (B) lost in the carry? look at the pick spot
        spot = dict(e, o=pick_o)
        if sy_relocate(n, spot, mark, "gripper NOT pressing at the lane edge: lost in the carry?") and \
                abs(mem_lane(n, spot)[1]) < n.lane_o[3] / 2:
            e["o"], e["cz"] = spot["o"], spot["cz"]
            return mem_fail(n, e, "lost in carry", mark)
    if hc is True:
        e["status"] = "done"
        mem_log(n, mark, "object %d placed" % e["id"])
        return True
    reason = getattr(n, "sy_fail", None) or "lost"
    if reason == "obstacle":
        e["status"] = "obstacle"
        mem_log(n, mark, "object %d is an obstacle" % e["id"])
        return "lost"
    return mem_fail(n, e, reason, mark)


def rescan(n, mark, why):
    """v11 r10 (1)(2) / v12 r17 (CJ: "scan from around the robot to far side"): still looks at the floor beside the robot
    on the left, in front, beside it on the right (RESCAN_NEAR, wrist home), then the survey pose straight ahead for the
    far side; the detections of all looks are merged (RESCAN_GATE, the nearest view kept). The memory's open / gone
    entries are matched to them, pending ones inside one of the frames (closer than RESCAN_CLEAR_R) and unmatched ->
    gone, leftover detections -> new entries; a "not found" skip seen again -> pending (once)."""
    n.rescan_why, n.rescan_done = None, mem_count(n, "done")
    n.stop()
    if n.lane_o is None:
        mark("MEMORY", "RESCAN (%s): no lane: memory unchanged" % why)
        return
    picker = PK.Picker(n)
    half = n.lane_o[3] / 2
    K = np.array(n.cinfo.k, float).reshape(3, 3)
    views, dets = [], []                                      # views: (base_link -> optical, h, w); dets: (odom, det, range)
    for p in list(RESCAN_NEAR) + [None]:
        if p is not None:
            if not aim_direct(n, picker, (p[0], p[1], -BASE_UP), q5=BOOT[4]):
                continue
        else:
            picker.send([500] + SURVEY[1:], None, 1.5)
        f = n.frame()
        tp = cam_pose(n, f[1]) if f is not None else None
        if tp is None:
            continue
        T, T_out = tp
        d = f[1]
        pose = n.pose_at(f[2])
        rec(n, "rescan", raw=(f[2], f[0], d, T, T_out), pose=pose, color="block",
            note="rescan (%s) %s" % (why, "far (survey pose)" if p is None else "near look at (%.2f, %+.2f)" % p))
        img = img_to_np(d)
        blocks, _ = find_blocks(img, K, T, d.encoding, T_out_base=T_out, out_frame="base_link", max_range=SURVEY_RANGE)
        views.append((np.linalg.inv(T) @ np.linalg.inv(T_out), img.shape[0], img.shape[1]))
        for b in not_cow(n, blocks, pose):
            if on_body(b["pos"], BODY_SELF_MARGIN) or max(b["length"], b["width"]) > V9_SIZE_MAX or (
                    b["length"] >= OBST_LEN and b["width"] <= OBST_MAX_W):
                continue                                      # the robot / too big / a bar
            o = to_odom_at(pose, b["pos"][:2])
            if abs(lane_coords(n, o[0], o[1])[1]) >= half or on_obstacle(n, o) is not None or near_pile(n, o):   # r18 (1)
                continue
            rng = math.hypot(b["pos"][0], b["pos"][1])
            world_add(n, o, b, None, rng)                     # v12 r13 (1)
            j = next((i for i, q in enumerate(dets) if math.hypot(q[0][0] - o[0], q[0][1] - o[1]) < RESCAN_GATE), None)
            if j is None:
                dets.append(((float(o[0]), float(o[1])), b, rng))
            elif rng < dets[j][2]:                            # the nearest view of it is kept
                dets[j] = ((float(o[0]), float(o[1])), b, rng)
    n.boot_pose()
    if not views:
        mark("MEMORY", "RESCAN (%s): no frame / camera pose: memory unchanged" % why)
        return

    def in_frame(o):                                          # the floor spot inside one of the frames, closer than RESCAN_CLEAR_R
        R = P.to_robot(n, o)
        if math.hypot(R[0], R[1]) > RESCAN_CLEAR_R:
            return False
        for Tinv, h, w in views:
            p = Tinv @ np.array([R[0], R[1], -BASE_UP + 0.02, 1.0])
            if p[2] <= 0.05:
                continue
            u, v = K[0, 0] * p[0] / p[2] + K[0, 2], K[1, 1] * p[1] / p[2] + K[1, 2]
            if 20 <= u < w - 20 and 20 <= v < h - 20:
                return True
        return False

    used, k_match, k_back, k_gone, k_new, k_rev = set(), 0, 0, 0, 0, 0
    order = {"retry1": 0, "pending": 1, "gone": 2}
    for e in sorted([e for e in mem_list(n) if e["status"] in order], key=lambda e: order[e["status"]]):
        best = None
        for i, (o, b, _) in enumerate(dets):
            dd = math.hypot(o[0] - e["o"][0], o[1] - e["o"][1])
            if i not in used and dd < RESCAN_GATE and (best is None or dd < best[0]):
                best = (dd, i)
        if best is not None:
            used.add(best[1])
            o, b, _ = dets[best[1]]
            e["o"], e["cz"] = o, b["pos"][2]
            if e["status"] == "gone":
                e["status"], e["reason"], k_back = "pending", "", k_back + 1
            else:
                k_match += 1
        elif e["status"] == "pending" and in_frame(e["o"]):
            e["status"], e["reason"], k_gone = "gone", "not in the rescan", k_gone + 1
    for i, (o, b, _) in enumerate(dets):
        if i in used:
            continue
        sk = [e for e in mem_list(n) if e["status"] == "skipped" and e["reason"] == "not found" and not e.get("revived")
              and math.hypot(o[0] - e["o"][0], o[1] - e["o"][1]) < RESCAN_GATE]
        if sk:                                                # (2) seen again: back in the list, once
            e = sk[0]
            e.update(o=o, cz=b["pos"][2], status="pending", reason="", tries=0, revived=True)
            k_rev += 1
            a_, c_ = mem_lane(n, e)
            mark("MEMORY", "RESCAN: object %d (skipped, not found) seen again at (%.2f, %+.2f): pending again" % (e["id"], a_, c_))
            continue
        n0 = len(mem_list(n))
        mem_add(n, o, b.get("color", "block"), b["pos"][2], max(b["length"], b["width"]), "rescan")
        k_new += len(mem_list(n)) - n0
    mark("MEMORY", "RESCAN (%s): %d object(s) in the lane in %d looks (beside / in front / far) | %d remembered matched, %d "
         "back from gone, %d not there anymore (gone), %d new, %d not-found skip(s) brought back" % (
             why, len(dets), len(views), k_match, k_back, k_gone, k_new, k_rev))
    mem_log(n, mark, "after the rescan")


def mem_report(n, mark):
    """SY (B): the skipped objects at the end"""
    sk = [e for e in mem_list(n) if e["status"] == "skipped"]
    mem_log(n, mark, "end of the mission")
    mark("MEMORY", "skipped objects: %s" % ("; ".join("object %d at (%.2f, %+.2f) odom (%.3f, %+.3f): %s" % (
        (e["id"],) + mem_lane(n, e) + e["o"] + (e["reason"],)) for e in sk) or "none"))


def drive_to5(n, x, y, yaw, v_max=0.25, timeout=40.0):
    """v5: park_table.drive_to with a speed floor on the real robot. Same goal test and gains; the commanded speed is
    min(v_max, max(V_MIN_GOTO, 1.5 x distance)) until the position is inside POS_TOL (v4: 1.5 x distance, so the last
    centimetres were commanded slower than the motors turn). Sim: no floor (identical to drive_to)."""
    vmin = min(V_MIN_GOTO, v_max) if REAL else 0.0
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        check_help(n)                                          # v9
        wx, wy, det = detour_goal(n, x, y)                     # v10: around an obstacle if it is in the way
        note_detour(n, det)
        if det is not None and det[0] == 0.0:                  # SY (TASK_231 D): detour refused (body would leave the lane): stop
            n.cmd.publish(Twist())
            return False
        dx, dy = x - n.pos[0], y - n.pos[1]
        dyaw = S.wrap(yaw - n.yaw)
        d = math.hypot(dx, dy)
        if d < P.POS_TOL and abs(dyaw) < P.YAW_TOL:
            n.cmd.publish(Twist())
            return True
        c, s = math.cos(n.yaw), math.sin(n.yaw)
        bx, by = c * dx + s * dy, -s * dx + c * dy             # error in the robot frame
        t = Twist()
        if d >= P.POS_TOL:
            if det is not None:                                # v10: toward the detour point
                ex, ey = wx - n.pos[0], wy - n.pos[1]
                bx, by = c * ex + s * ey, -s * ex + c * ey
            dw = max(1e-6, math.hypot(bx, by))
            v = min(v_max, max(vmin, 1.5 * (d if det is None else max(dw, 0.05))))
            t.linear.x, t.linear.y = v * bx / dw, v * by / dw
        else:                                                  # position reached, only the heading left
            t.linear.x, t.linear.y = 1.5 * bx, 1.5 * by
        t.angular.z = max(-P.W_MAX, min(P.W_MAX, 2.0 * dyaw))
        n.cmd.publish(t)
        time.sleep(0.03)
    n.cmd.publish(Twist())
    return False


def drive(n, gx, gy, gyaw, max_step=None, slow=False):
    """clamped go-to-pose, at most max_step metres of travel. Returns the distance still left to the clamped goal."""
    gx, gy, gyaw, clamped = clamp(n, gx, gy, gyaw)
    dx, dy = gx - n.pos[0], gy - n.pos[1]
    dist = math.hypot(dx, dy)
    if max_step is not None and dist > max_step:
        k = max_step / dist
        sx, sy = n.pos[0] + dx * k, n.pos[1] + dy * k
    else:
        sx, sy = gx, gy
    drive_to5(n, sx, sy, gyaw, v_max=V_MAX * (0.6 if slow else 1.0), timeout=40)   # v5: speed floor on the real robot
    return math.hypot(gx - n.pos[0], gy - n.pos[1]), clamped


def match_gate(cubes, color, pred_R, gate):
    """v4: the detection of this colour (on the floor) nearest the predicted position, within gate"""
    best = None
    for c in cubes:
        d = math.hypot(c["pos"][0] - pred_R[0], c["pos"][1] - pred_R[1])
        if c["color"] == color and c["pos"][2] < 0.0 and d < gate and (best is None or d < best[0]):
            best = (d, c)
    return best[1] if best else None


def match(cubes, color, pred_R):
    """the detection of this colour nearest the predicted position (base_link xy), within TRACK_GATE"""
    best = None
    for c in cubes:
        d = math.hypot(c["pos"][0] - pred_R[0], c["pos"][1] - pred_R[1])
        if c["color"] == color and d < TRACK_GATE and (best is None or d < best[0]):
            best = (d, c)
    return best[1] if best else None


def side_line_now(n, sgn):
    """the lane line on side sgn (+1 left, -1 right) as (point, direction) in odom, from the remembered lane"""
    cx, cy, cyaw, w = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    return (cx - s * sgn * w / 2, cy + c * sgn * w / 2), (c, s)


def drop_spot(n, sgn, others_o):
    """drop spot in odom: just outside the side line, beside the turntable at the robot's position along the lane,
    moved along the lane until it is CLEAR_R from every cube already seen out there"""
    cx, cy, cyaw, w = n.lane_o
    c, s = math.cos(cyaw), math.sin(cyaw)
    turn_o = P.to_odom(n, (TURN_X, 0.0))
    g_o = getattr(n, "gather_o", None)                    # v7 r2: the gather spot (odom, set by the survey), else beside the robot
    a0, _ = lane_coords(n, *(g_o if g_o is not None else turn_o))
    lat = sgn * (w / 2 + DROP_OUT)
    for k in (0, 1, -1, 2, -2, 3, -3):
        a = a0 + k * CLEAR_R
        x, y = cx + c * a - s * lat, cy + s * a + c * lat
        if all(math.hypot(x - ox, y - oy) >= CLEAR_R for ox, oy in others_o):
            return (x, y), k != 0
    return (cx + c * a0 - s * lat, cy + s * a0 + c * lat), False


def to_odom_at(pose, p):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([x + c * p[0] - s * p[1], y + s * p[0] + c * p[1]])


def vel_toward(n, gx, gy, gyaw, vmax=None, lim_extra=0.0):
    """one velocity command toward a CLAMPED goal pose (body stays in the lane). Returns the remaining distance."""
    check_help(n)                                      # v9
    vmax = V_TRACK if vmax is None else vmax           # read at call time (--speed scales it)
    gx, gy, gyaw, _ = clamp(n, gx, gy, gyaw, lim_extra)
    dx, dy = gx - n.pos[0], gy - n.pos[1]
    c, s = math.cos(n.yaw), math.sin(n.yaw)
    bx, by = c * dx + s * dy, -s * dx + c * dy
    err = math.hypot(bx, by)
    wx, wy, det = detour_goal(n, gx, gy)               # v10: around an obstacle if it is in the way
    note_detour(n, det)
    if det is not None and det[0] == 0.0:              # SY (TASK_231 D): detour refused (body would leave the lane): stop
        n.cmd.publish(Twist())
        n.det_refused = True                           # v11 r9 (2): carry_place puts the block down from here
        return err
    if det is not None:
        ex, ey = wx - n.pos[0], wy - n.pos[1]
        bx, by = c * ex + s * ey, -s * ex + c * ey
    dw = math.hypot(bx, by)
    v = max(V_MIN_TRACK, min(vmax, K_POS * (err if det is None else max(dw, 0.05)))) if err > SETTLE_TOL else 0.0
    t = Twist()
    if dw > 1e-6:
        t.linear.x, t.linear.y = v * bx / dw, v * by / dw
    t.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * S.wrap(gyaw - n.yaw)))
    n.cmd.publish(t)
    return err


JOINT5_AXIS = np.array([-0.000183, 0.0, -1.0])   # URDF joint5 axis (link5 frame); the jaws close along guide_rod_link y


def jaw_state(n):
    """(closing-direction yaw in base_link [deg], sign of the wrist axis' z) from TF; None if TF is missing"""
    try:
        g = n.tfb.lookup_transform("base_link", "guide_rod_link", Time())
        l5 = n.tfb.lookup_transform("base_link", "link5", Time())
    except Exception:  # noqa: BLE001
        return None
    Rg = quat_to_T(g.transform.translation, g.transform.rotation)[:3, :3]
    R5 = quat_to_T(l5.transform.translation, l5.transform.rotation)[:3, :3]
    yax = Rg[:, 1]
    return math.degrees(math.atan2(yax[1], yax[0])), (1.0 if (R5 @ JOINT5_AXIS)[2] > 0 else -1.0)


def wrist_for_faces(n, cube_yaw_R, long_=False):
    """servo-5 pulse that turns the jaws so they close on two opposite FACES of the cube (not its corners).
    cube_yaw_R: a side direction of the cube in base_link (deg, any of the 4). Returns (pulse, turn_deg) or None."""
    js = jaw_state(n)
    if js is None or "joint5" not in n.js or cube_yaw_R is None:
        return None
    alpha, sgn = js
    if long_:                                            # v7: a LONG block is gripped across its narrow side, so the
        d = (cube_yaw_R + 90.0 - alpha) % 180.0          # jaws close at right angles to the long side (same every 180)
        if d > 90.0:
            d -= 180.0                                   # smallest turn, -90..+90 deg
    else:
        d = (cube_yaw_R - alpha) % 90.0                  # a cube looks the same every 90 deg
        if d > 45.0:
            d -= 90.0                                    # smallest turn, -45..+45 deg
    turn = sgn * math.radians(d) * (WRIST_REAL_SIGN if REAL else 1.0)   # v5: mirrored on the real robot (WRIST_REAL_SIGN)
    q5 = n.js["joint5"] + turn                          # axis up: +q turns the jaws counter-clockwise (seen from above)
    n.wrist_dbg = "cube side %.0f deg, jaws close along %.0f deg (base_link, TF), wrist axis sign %+d, real-robot mirror %+d, joint5 %.2f -> %.2f rad" % (
        cube_yaw_R % 90.0, alpha, int(sgn), int(WRIST_REAL_SIGN if REAL else 1), n.js["joint5"], q5)   # v5: for the log
    return max(0.0, min(1000.0, 500 + q5 / S.RAD_PER_PULSE)), d


def pick_goal(n, cube_o):
    """odom goal pose that puts the cube at the grasp spot (clamped to the lane later), parallel to the lane"""
    yaw = n.lane_o[2] if n.lane_o else n.yaw
    c, s = math.cos(yaw), math.sin(yaw)
    gx, gy = cube_o[0] - c * GRASP_X, cube_o[1] - s * GRASP_X
    if n.lane_o is not None and getattr(n, "obstacles", None):   # v11 r4 (3): keep the body off a bar at the pick spot
        a, l = lane_coords(n, gx, gy)
        for ob in n.obstacles:
            tb = obst_box(n, ob, BAR_SIDE_MARGIN)
            if tb[0] < a < tb[1] and tb[2] < l < tb[3]:
                bar_l = 0.5 * (lane_coords(n, *ob["p1"])[1] + lane_coords(n, *ob["p2"])[1])
                l_new = tb[2] - 0.005 if bar_l > l else tb[3] + 0.005
                n.pick_shift = (ob["why"], l, l_new)          # logged once at the PICK line
                gx, gy = lane_to_odom(n, a, l_new)
                l = l_new
    return gx, gy, yaw


def _fake(pose):
    return type("Pose", (), {"pos": pose[:2], "yaw": pose[2]})()


def sim_gap(n):
    """v7 r3 (sim): (gap between the jaws now, gap the close command asks for) in m from Isaac Sim's joint_states
    and the sim bridge's pulse map (pulse 150 = open ... 600 = closed, q -1.638 rad); None without jaw readings."""
    j = getattr(n, "jaw", None)
    if not j or "left_jaw_joint" not in j or "right_jaw_joint" not in j:
        return None
    f = max(0.0, min(1.0, (PK.GRIP_CLOSE - 150.0) / 450.0))
    return (JAW_OPEN_GAP - abs(j["left_jaw_joint"]) - abs(j["right_jaw_joint"]), JAW_OPEN_GAP - 2 * 0.0115995 * 1.638 * f)


def holding(n):
    """v5 r3 HOLDING CHECK (real robot only): (True | False | None, real pulse, temperature). True = the gripper servo
    stopped GRIP_HOLD_MIN or more below its close command (something between the jaws); False = it reached the command
    (jaws empty); None = no reading (sim, or the read failed): the caller carries on as before.
    Reads position + temperature only (never voltage / torque)."""
    rd = getattr(n, "reader", None)
    if rd is None:
        g = sim_gap(n)                                        # v7 r3 (sim): the jaw positions instead of a servo reading
        if g is None:
            return None, None, None
        has = bool(g[0] - g[1] >= SIM_HOLD_MIN)
        n.sim_grip_note = "sim jaws stopped %.1f mm apart (the close command asks for %.1f mm): %s" % (
            1000 * g[0], 1000 * g[1], "holding something %.0f mm wide" % (1000 * g[0]) if has else "NOTHING in the jaws")
        return has, None, None
    try:
        gp, gt = rd.read(10, tries=2)
    except Exception:  # noqa: BLE001
        gp, gt = None, None
    if gp is None:
        return None, None, gt
    cmd = getattr(n, "grip_hold", None) or PK.GRIP_CLOSE      # v7: the contact close holds at its own command
    return bool(cmd - gp >= GRIP_HOLD_MIN), gp, gt


def close_to_contact(n, picker):
    """v7, real robot (v10 r3: fast pre-close + press check, header r3): pre-close to CONTACT_PRE, then CONTACT_STEP
    steps until the gripper servo's reading falls CONTACT_LAG behind the command (contact), then hold CONTACT_SQUEEZE
    past that reading and raise the hold by PRESS_STEP until the servo stays PRESS_LAG below it (pressing); never past
    CONTACT_LIMIT. Position + temperature are read, never voltage / torque. Returns (True | False | None, real pulse,
    temperature, hold command): False = no contact, or no press, up to CONTACT_LIMIT; None = no servo reading."""

    def read():
        try:
            return n.reader.read(10, tries=2)
        except Exception:  # noqa: BLE001
            return None, None

    def settled():                                            # v10 r5: the servo's position once it has stopped moving
        gp0, gt0 = read()
        for _ in range(SETTLE_TRIES):
            if gp0 is None:
                return None, gt0
            time.sleep(SETTLE_GAP)
            gp1, gt0 = read()
            if gp1 is None or abs(gp1 - gp0) <= SETTLE_TOL:
                return gp1, gt0
            gp0 = gp1
        return gp0, gt0
    n.grip_hold, n.grip_note, n.grip_contact = None, "", None
    ew, n.expect_w = getattr(n, "expect_w", None), None       # v11 r8 (2): the straight-down width, first close only
    cmd = CONTACT_PRE
    if ew is not None:
        cmd = max(CONTACT_PRE, min(CONTACT_LIMIT - CONTACT_STEP, CONTACT_REF + (30.0 - 1000.0 * ew - PRE_MARGIN) * CONTACT_PER_MM))
    n.grip_pre = (cmd, ew)
    cmd = min(cmd, CONTACT_LIMIT)
    picker.send(None, cmd, CONTACT_PRE_DT)                    # fast: nothing that fits touches before this
    gp, gt = read()
    if gp is None:
        return None, None, gt, None
    contact = None
    if cmd - gp >= CONTACT_LAG:                               # (something as wide as the opening? only if it stays)
        gp, gt = settled()
        if gp is None:
            return None, None, gt, None
        contact = gp if cmd - gp >= CONTACT_LAG else None
    while contact is None and cmd < CONTACT_LIMIT:
        cmd = min(CONTACT_LIMIT, cmd + CONTACT_STEP)
        picker.send(None, cmd, CONTACT_DT)
        gp, gt = read()
        if gp is None:
            return None, None, gt, None
        if cmd - gp >= CONTACT_LAG:                           # v10 r5: a lag counts only if it stays once settled
            gp, gt = settled()
            if gp is None:
                return None, None, gt, None
            if cmd - gp >= CONTACT_LAG:
                contact = gp
    if contact is None:
        return False, gp, gt, cmd
    n.grip_contact = contact                                  # v10 r4: for the width check
    hold, tries = min(CONTACT_LIMIT, contact + CONTACT_SQUEEZE), 0
    while True:                                               # PRESS CHECK (v10 r5: on a settled reading)
        picker.send(None, hold, CONTACT_DT)
        gp, gt = settled()
        if gp is None or hold - gp >= PRESS_LAG:
            break
        if hold >= CONTACT_LIMIT:
            n.grip_note = "touched at %d but no press up to %d" % (contact, CONTACT_LIMIT)
            return False, gp, gt, hold
        hold, tries = min(CONTACT_LIMIT, hold + PRESS_STEP), tries + 1
    n.grip_hold = hold
    n.grip_note = "touched at %d, pressing: hold %d, servo at %s (%s below)%s" % (
        contact, hold, gp, "?" if gp is None else int(hold - gp), "" if not tries else ", hold raised %d time(s)" % tries)
    return True, gp, gt, hold


def wrist_step(attempt, wide, widths):
    """v10 r7 (CJ: "for rectangular objects ... not by the longer side, the shorter side"): what to do after grip
    `attempt` touched `wide` mm (None = no reading); widths = earlier touches. 'keep' = hold this grip,
    'turn' = wrist 90 deg and grip again, 'back' = wrist back to the first way and grip again. The jaws measure the
    width, not the camera (its sizes read small on the real robot, 2026-12-05)."""
    if wide is None or attempt >= 3:
        return "keep"
    if attempt == 1:
        return "turn" if wide > WIDE_MM else "keep"
    first = widths[0]
    if first is None or wide <= first + SAME_MM:
        return "keep"                                         # narrower, or about the same (round / square): keep
    if attempt == 2 and wide <= first + 1000.0 * SQUARE_TOL:  # SY (TASK_229 b): a little wider = roughly square: keep
        return "square"
    return "back"


def top_profile(depth, K, T, enc, c):
    """v11 r6: the object's top height across its short side, 8 bins over its middle 70 % along the long side (90th
    percentile of the height above the fitted floor in each bin) -> (edges / middle ratio, the 8 heights in m) or
    (None, None). c: a block_find detection (pos_b, heading_deg, length, width in base_footprint)."""
    z = depth_m(depth, enc)
    v, u = np.nonzero(np.isfinite(z) & (z > BF.MIN_RANGE) & (z < BF.MAX_RANGE))
    zz = z[v, u]
    pb = np.stack([(u - K[0, 2]) * zz / K[0, 0], (v - K[1, 2]) * zz / K[1, 1], zz], 1) @ T[:3, :3].T + T[:3, 3]
    pl = floor_plane(pb)
    if pl is None:
        return None, None
    h = pb @ pl[0] + pl[1]
    a = math.radians(c["heading_deg"])
    rel = pb[:, :2] - np.array(c["pos_b"][:2])
    s_l, s_w = rel @ np.array([math.cos(a), math.sin(a)]), rel @ np.array([-math.sin(a), math.cos(a)])
    L, W = c["length"], c["width"]
    m = (np.abs(s_l) < 0.35 * L) & (np.abs(s_w) < 0.5 * W) & (h > BF.H_MIN)
    edges = np.linspace(-0.5 * W, 0.5 * W, 9)
    prof = []
    for i in range(8):
        mm = m & (s_w >= edges[i]) & (s_w < edges[i + 1])
        prof.append(float(np.percentile(h[mm], 90)) if mm.sum() > 5 else float("nan"))
    prof = np.array(prof)
    mid = np.nanmean(prof[3:5])
    if not np.isfinite(mid) or mid <= 0:
        return None, None
    return float(np.nanmean(prof[[0, 1, 6, 7]]) / mid), prof


def down_look(n, picker, cube_o, mark):
    """v11 r4 (2): camera straight above the object (DOWN_POSES), one still look, block_find at full resolution.
    Returns dict(o, cz, height, length, width, yaw_o, long) of the object seen WHOLE there, or None."""
    c_R = P.to_robot(n, cube_o)
    r = math.hypot(c_R[0] - G.AX, c_R[1])
    if not DOWN_POSES[0][0] - 0.005 <= r <= DOWN_POSES[-1][0] + 0.005:
        mark("PICK", "straight-down look: object %.3f m from the turntable axis, outside the poses (%.2f-%.2f m): skipped" % (
            r, DOWN_POSES[0][0], DOWN_POSES[-1][0]))
        return None
    j234 = min(DOWN_POSES, key=lambda e: abs(e[0] - r))[1]
    j1 = min(max(500 + math.atan2(c_R[1], c_R[0] - G.AX) / G.RAD_PER_PULSE, G.P_LIM[0][0]), G.P_LIM[0][1])
    cur = n.pulses()
    Pp = [j1, j234[0], j234[1], j234[2], cur[4]]
    picker.send(Pp, None, 0.3 + max(abs(a - b) for a, b in zip(Pp[:4], cur[:4])) / AIM_SPEED)
    f = n.frame()                                         # r5 (1): stop, settle, one frame - NOT n.look() (no lane /
    T = T_out = None                                      # obstacle / memory / cow side effects)
    if f is not None:
        try:
            try:
                tr = n.tfb.lookup_transform("base_footprint", f[1].header.frame_id, Time.from_msg(f[1].header.stamp))
            except Exception:  # noqa: BLE001
                tr = n.tfb.lookup_transform("base_footprint", f[1].header.frame_id, Time())
            to = n.tfb.lookup_transform("base_link", "base_footprint", Time())
            T, _ = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation))
            T_out = quat_to_T(to.transform.translation, to.transform.rotation)
        except Exception:  # noqa: BLE001
            T = None
    if f is None or T is None:
        mark("PICK", "straight-down look: no frame / no camera pose: earlier estimates kept")
        return None
    raw = (f[2], f[0], f[1], T, T_out)
    stamp, dmsg = f[2], f[1]
    K = np.array(n.cinfo.k, float).reshape(3, 3)
    cubes, _ = find_blocks(img_to_np(dmsg), K, T, dmsg.encoding, T_out_base=T_out, out_frame="base_link")   # full resolution
    pose = n.pose_at(stamp)
    best = None
    for c in cubes:
        if on_body(c["pos"], 0.01):                           # r5 (1): the robot's front bumper / jaws in the view
            continue
        d = math.hypot(c["pos"][0] - c_R[0], c["pos"][1] - c_R[1])
        if d < 0.05 and (best is None or d < best[0]):
            best = (d, c)
    rec(n, "down", raw=raw, pose=pose, color="block", cube_R=None if best is None else best[1]["pos"][:2],
        cz=None if best is None else best[1]["pos"][2], note="straight-down look (full resolution)")
    if best is None:
        hole = ""
        try:                                                  # v11 r9 (3): no depth where the object should be?
            p = np.linalg.inv(T) @ np.linalg.inv(T_out) @ np.array([c_R[0], c_R[1], -BASE_UP + 0.02, 1.0])
            if p[2] > 0:
                u, v = int(K[0, 0] * p[0] / p[2] + K[0, 2]), int(K[1, 1] * p[1] / p[2] + K[1, 2])
                z = img_to_np(dmsg)[max(0, v - 15):v + 15, max(0, u - 15):u + 15]
                if z.size and (z == 0).mean() > 0.5:
                    hole = " | NO depth on %.0f %% of the object's spot (pixel %d, %d): too close for the depth camera" % (
                        100 * (z == 0).mean(), u, v)
        except Exception:  # noqa: BLE001
            pass
        mark("PICK", "straight-down look (servos %s): no object within 5 cm of (%.3f, %+.3f): earlier estimates kept%s" % (
            [int(round(v)) for v in Pp[:4]], c_R[0], c_R[1], hole))
        return None
    d, c = best
    if c.get("edge"):
        mark("PICK", "straight-down look: the object is cut off at the view's edge (%.0f x %.0f mm): earlier estimates kept" % (
            1000 * c["length"], 1000 * c["width"]))
        return None
    o = to_odom_at(pose, c["pos"][:2])
    ratio, prof = top_profile(img_to_np(dmsg), K, T, dmsg.encoding, c)   # r6: round or flat top
    out = dict(o=(float(o[0]), float(o[1])), cz=float(c["pos"][2]), height=float(c.get("height") or 2 * (c["pos"][2] + BASE_UP)),
               length=float(c["length"]), width=float(c["width"]), long=bool(c.get("heading_ok")),
               yaw_o=None if c.get("heading_out_deg") is None else c["heading_out_deg"] + math.degrees(pose[2]),
               round=ratio is not None and ratio < ROUND_RATIO)
    mark("PICK", "straight-down look: object %.0f x %.0f mm, %.0f mm tall, at (%.3f, %+.3f) base_link (%.0f mm from the "
         "earlier estimate) | top %s (edges at %s of the middle height; across the short side %s mm)" % (
             1000 * out["length"], 1000 * out["width"], 1000 * out["height"], c["pos"][0], c["pos"][1], 1000 * d,
             "ROUND" if out["round"] else "flat", "?" if ratio is None else "%.0f %%" % (100 * ratio),
             "?" if prof is None else " ".join("-" if not np.isfinite(x) else "%.0f" % (1000 * x) for x in prof)))
    return out


def track_pick(n, picker, color, cube_o, cz, mark):
    """v2: base drives to the pick spot at CONTROL_HZ while the vision thread re-measures the cube and the arm keeps
    the camera on it; PRE_START from the spot the arm goes to pre-grasp; grasp, wrist turned to the faces, close,
    lift without waiting. Returns (ok, cz)."""
    V, dt = n.vision, 1.0 / CONTROL_HZ
    t0, t_aim, seen_stamp, phase, seen_n, cube_yaw_o = time.monotonic(), -1e9, None, "track", 0, None
    t_seen, closing = -1e9, False                             # v7 r5: frame time of the last sighting; driving on past FINAL_DIST
    n.pick_shift = None                                       # v11 r4 (3)
    n.expect_w = None                                         # v11 r8 (2)
    cube_long = False                                         # v7: long block (from the last still look)
    trk_whole = []                                            # v11 r2: the last TRACK_WHOLE_N whole views while driving in
    aim_end = -1.0                                            # v4: frames before this time (node clock) are not used
    V.start_new()
    try:
        while time.monotonic() - t0 < TRACK_MAX_S:
            L = V.latest
            if L is not None and L[0] != seen_stamp:
                seen_stamp, pose_f, res = L
                c = match(res[1], color, P.to_robot(_fake(pose_f), cube_o))
                if c is not None and seen_stamp < aim_end:        # v4: camera was moving: don't trust this frame
                    rec(n, "approach_moving", pose=pose_f, color=color, cube_R=c["pos"][:2], cz=c["pos"][2],
                        cube_o=cube_o, note="arm moving: frame ignored")
                    c = None
                elif c is not None:
                    cube_o, cz, seen_n = to_odom_at(pose_f, c["pos"][:2]), c["pos"][2], seen_n + 1
                    t_seen = seen_stamp
                    if c.get("heading_out_deg") is not None:
                        cube_yaw_o = c["heading_out_deg"] + math.degrees(pose_f[2])
                        if not c.get("edge"):                 # v11 r2: a WHOLE view (not cut off at the view's edge)
                            trk_whole = (trk_whole + [((c.get("length") or 0.0), None, cube_yaw_o, bool(c.get("heading_ok")),
                                                       (c.get("length"), c.get("width"), bool(c.get("heading_ok"))))])[-TRACK_WHOLE_N:]
                rec(n, "approach", pose=pose_f, color=color, cube_R=c["pos"][:2] if c is not None else None,
                    cz=cz, cube_o=cube_o, note="seen" if c is not None else "NOT seen (kept the last estimate)")
            gx, gy, gyaw = pick_goal(n, cube_o)
            err = vel_toward(n, gx, gy, gyaw)
            cube_R = P.to_robot(n, cube_o)
            if phase == "track":
                if n.now() - t_aim > TRACK_AIM_EVERY:         # v7 r5: node clock, as aim_end (was wall time: see r5)
                    t_aim = n.now()
                    Pp = G.gaze_pose([cube_R[0], cube_R[1], cz], n.pulses())
                    if Pp is not None:
                        n.send_nb(Pp, None, AIM_DUR)
                        aim_end = n.now() + AIM_DUR + ARM_SETTLE
                live = n.now() - t_seen <= TRACK_FRESH        # v7 r5: the camera saw the block while driving, just now
                if closing and (err <= SETTLE_TOL or not live):
                    mark("APPROACH", "%s cube: %s" % (color, (
                        "base at the pick spot on the camera's running estimate (seen %d times while driving): one still look "
                        "before the grab" % seen_n) if live else (
                        "sight lost %.3f m from the pick spot (seen %d times while driving): live looks" % (err, seen_n))))
                    break
                if err < FINAL_DIST and not closing:
                    if not live:                              # v4: stop trusting the moving estimate
                        mark("APPROACH", "%s cube %.3f m from the pick spot (seen %d times while driving): live looks" % (
                            color, err, seen_n))
                        break
                    closing = True                            # v7 r5: in sight -> no stop here
                    mark("APPROACH", "%s cube %.3f m from the pick spot and in sight (seen %d times while driving, last %.1f s "
                         "ago): driving on without stopping" % (color, err, seen_n, n.now() - t_seen))
            time.sleep(dt)
        V.stop_new()
        n.stop()
        backups, left, best_dir = 0, float("inf"), None      # v10 r4: best_dir = (length, live look no.)
        cut_dir, dir_backup = None, False                     # v11 r1 (2): longest CUT-OFF view (fallback); backed up for a whole view
        trk_dir = max(trk_whole, key=lambda v: v[0]) if trk_whole else None   # v11 r2: longest remembered whole approach view
        if trk_dir is not None:
            trk_dir = trk_dir[:1] + ("driving in (longest of the last %d whole frames)" % len(trk_whole),) + trk_dir[2:]
        full_k = None                                         # v10 r11: the last live look that saw the block whole
        full_len = 0.0                                        # v10 r15: the longest whole view's length (m)
        for k in range(FINAL_LOOKS):                          # v4 LIVE GRAB: still -> aim -> fresh look -> correct
            ob = on_obstacle(n, cube_o)                       # v10
            if ob is not None:
                mark("APPROACH", "%s cube is an OBSTACLE (%s): not picked, back to LOOK" % (color, ob["why"]))
                n.sy_fail = "obstacle"                        # SY (TASK_231 B): failure kind for the memory
                return None, cz
            cube_R = P.to_robot(n, cube_o)
            aimed = n.aim((cube_R[0], cube_R[1], cz))         # blocks until the arm is there
            r2 = n.look() if aimed else None                  # stop + settle + a frame taken NOW
            seen = match_gate(r2[1], color, cube_R, LIVE_GATE) if r2 else None
            how = "aimed look"
            if seen is None:                                  # v4 RE-FIND: wide view from the boot pose
                n.boot_pose()
                r3 = n.look()
                seen = match_gate(r3[1], color, cube_R, WIDE_GATE if cube_R[0] >= NEAR_X else WIDE_GATE_NEAR) if r3 else None   # v12 r16
                how = "wide look (boot pose)"
            if seen is None:
                if backups < MAX_BACKUPS and cube_R[0] < NEAR_X and rescue_back_ok(n, mark):   # v4 BACKWARD (v12 r11 (2))
                    backups += 1
                    yaw = n.lane_o[2] if n.lane_o else n.yaw
                    bx, by = n.pos[0] - BACKUP_STEP * math.cos(yaw), n.pos[1] - BACKUP_STEP * math.sin(yaw)
                    mark("APPROACH", "live look %d: %s cube not in view (estimate %.3f m ahead): backing up %.2f m "
                         "(%d/%d)" % (k + 1, color, cube_R[0], BACKUP_STEP, backups, MAX_BACKUPS))
                    rec(n, "live_backup", raw=getattr(n, "_last_look_raw", None), pose=(n.pos[0], n.pos[1], n.yaw),
                        color=color, cube_R=cube_R, cz=cz, cube_o=cube_o, note="not seen")
                    drive(n, bx, by, yaw, slow=True)
                    continue
                mark("APPROACH", "live look %d: %s cube not found (aimed + wide look, estimate %.3f, %+.3f): back to "
                     "LOOK" % (k + 1, color, cube_R[0], cube_R[1]))
                rec(n, "live_lost", raw=getattr(n, "_last_look_raw", None), pose=(n.pos[0], n.pos[1], n.yaw),
                    color=color, cube_R=cube_R, cz=cz, cube_o=cube_o, note="not found")
                n.sy_fail = "not found in the live looks"     # SY (TASK_231 B)
                return None, cz
            cut = bool(seen.get("edge"))                      # v10 r11 (real 09:42, CJ: gripped half the block): a block cut
            s_len = seen.get("length") or 0.0                 # off by the view's edge has its centre moved AWAY from the robot.
            severe = cut and full_k is not None and s_len < CUT_SEVERE * full_len   # r15: only a SEVERE cut keeps the old view
            if severe:                                        # (odometry carried it: 1-2.4 cm off after a slide, 09:59)
                cut_note = " | CUT OFF badly at the view's edge (%.0f mm long, whole view %.0f mm): kept the estimate from live look %d (odom)" % (
                    1000 * s_len, 1000 * full_len, full_k)
            else:
                if not cut:
                    cut_note = ""
                elif full_k is None:
                    cut_note = " | cut off at the view's edge, no whole view yet: used"
                else:
                    cut_note = " | cut off at the view's edge but mildly (%.0f mm long, whole view %.0f mm): used (fresher than odometry)" % (
                        1000 * s_len, 1000 * full_len)
                if not cut:
                    full_k, full_len = k + 1, max(full_len, s_len)
                cube_o, cz = P.to_odom(n, seen["pos"][:2]), seen["pos"][2]
                if seen.get("heading_out_deg") is not None:   # v11 r1 (2): (length, look no., heading odom, long, held size)
                    view = ((seen.get("length") or 0.0), "live look %d" % (k + 1), seen["heading_out_deg"] + math.degrees(n.yaw),
                            bool(seen.get("heading_ok")), (seen.get("length"), seen.get("width"), bool(seen.get("heading_ok"))))
                    if not cut and (best_dir is None or view[0] > best_dir[0]):
                        best_dir = view                       # v10 r4: the LONGEST WHOLE view decides (r1: whole only)
                    elif cut and (cut_dir is None or view[0] > cut_dir[0]):
                        cut_dir = view
            gx, gy, gyaw = pick_goal(n, cube_o)
            left, clamped = gap(n, gx, gy, gyaw)
            cube_R = P.to_robot(n, cube_o)
            mark("APPROACH", "live look %d (%s): %s cube at (%.3f, %+.3f), base %.3f m from the pick spot%s%s" % (
                k + 1, how, color, cube_R[0], cube_R[1], left, " (lane edge: the arm reaches sideways)" if clamped else "", cut_note))
            rec(n, "live", raw=getattr(n, "_last_look_raw", None), pose=(n.pos[0], n.pos[1], n.yaw), color=color,
                cube_R=cube_R, cz=cz, cube_o=cube_o, err=left, note=how)
            if left < GRASP_TOL and best_dir is None and trk_dir is None and not dir_backup and rescue_back_ok(n, mark):   # r1 (2): never seen whole -> back up once (r2: nor while driving in)
                dir_backup = True
                yaw = n.lane_o[2] if n.lane_o else n.yaw
                bx, by = n.pos[0] - BACKUP_STEP * math.cos(yaw), n.pos[1] - BACKUP_STEP * math.sin(yaw)
                mark("APPROACH", "live look %d: at the pick spot, but no live look saw the %s cube WHOLE (grip direction "
                     "unknown): backing up %.2f m to see it whole" % (k + 1, color, BACKUP_STEP))
                drive(n, bx, by, yaw, slow=True)
                continue
            if left < GRASP_TOL:
                break
            drive(n, gx, gy, gyaw, max_step=APPROACH_STEP, slow=True)
        if left > 1.5 * GRASP_TOL:                            # v4: never settled at the grasp spot -> look again (v5: 1.5 x the wider tolerance = 3 cm; v4 2 x 1.2 cm)
            mark("APPROACH", "%s cube: base still %.3f m from the pick spot after %d looks: back to LOOK" % (
                color, left, FINAL_LOOKS))
            n.sy_fail = "base not at the pick spot"           # SY (TASK_231 B)
            return None, cz
        down_dir, height, rnd = None, None, False
        dl = down_look(n, picker, cube_o, mark)               # v11 r4 (2): straight-down look, full resolution
        ref = max([v[0] for v in (best_dir, trk_dir) if v] or [0.0])
        if dl is not None and ref > 0 and dl["length"] < DOWN_MIN_SHARE * ref:   # v11 r10 (3): only a piece of it
            mark("PICK", "straight-down look IGNORED: %.0f mm long vs %.0f mm in the longest whole view (below %.0f %%): "
                 "earlier estimates kept" % (1000 * dl["length"], 1000 * ref, 100 * DOWN_MIN_SHARE))
            dl = None
        if dl is not None:
            cube_o, cz, height, rnd = dl["o"], dl["cz"], dl["height"], dl["round"]
            n.expect_w = dl["width"]                          # v11 r8 (2): the fast pre-close goes to this + PRE_MARGIN
            if dl["yaw_o"] is not None:
                down_dir = (dl["length"], "the straight-down look", dl["yaw_o"], dl["long"], (dl["length"], dl["width"], dl["long"]))
        if getattr(n, "pick_shift", None):                    # v11 r4 (3)
            mark("PICK", "pick spot moved sideways off the bar (%s): base %+.3f -> %+.3f m across the lane, the arm reaches "
                 "sideways" % n.pick_shift)
            n.pick_shift = None
        cube_R = P.to_robot(n, cube_o)
        mark("PICK", "%s cube at (%.3f, %+.3f) base_link, z %.3f" % (color, cube_R[0], cube_R[1], cz))
        n.last_pick_o = (float(cube_o[0]), float(cube_o[1]))   # v11 r3: the held object, left out of the put-down's way check
        ax = [cube_R[0] - G.AX, cube_R[1], cz + G.ZOFF]
        top_h = height if height is not None else 2.0 * (cz + BASE_UP)   # v11 r4 (1): top above the floor (centre = top / 2)
        floor_ax = -BASE_UP + G.ZOFF
        tip_lo = floor_ax + GRASP_TIP_MIN
        if rnd:                                               # v11 r6: round top -> at its widest line (the middle)
            tip_top = floor_ax + top_h - GRIP_DEPTH_ROUND
            tip_c = floor_ax + top_h / 2.0 - ROUND_BELOW
            grasp = [ax[0], ax[1], max(tip_c, tip_lo, tip_top)]
            why_t = ("limited to %.0f mm below the top" % (1000 * GRIP_DEPTH_ROUND) if grasp[2] == tip_top and tip_top > tip_c
                     else "floor clearance %.0f mm" % (1000 * GRASP_TIP_MIN) if grasp[2] == tip_lo and tip_lo > tip_c
                     else "%.0f mm below its middle" % (1000 * ROUND_BELOW))
        else:
            tip_top = floor_ax + top_h - GRIP_DEPTH_MAX
            grasp = [ax[0], ax[1], max(ax[2] - PK.GRASP_BELOW, tip_lo, tip_top)]   # v10 r5 floor clearance; r4: depth limit
            why_t = ("limited to %.0f mm below the top" % (1000 * GRIP_DEPTH_MAX) if grasp[2] == tip_top and tip_top > ax[2] - PK.GRASP_BELOW
                     else "floor clearance %.0f mm" % (1000 * GRASP_TIP_MIN) if grasp[2] == tip_lo and tip_lo > ax[2] - PK.GRASP_BELOW
                     else "%.0f mm below the centre" % (1000 * PK.GRASP_BELOW))
        n.grasp_tip_z = grasp[2] - G.ZOFF                  # v10 r5: fingertip height (base_link) the block was gripped at
        mark("PICK", "fingertips %.0f mm above the floor (%s object %.0f mm tall%s: %.0f mm of it between the jaws, %s)" % (
            1000 * (grasp[2] - floor_ax), "ROUND" if rnd else "flat", 1000 * top_h,
            ", from the straight-down look" if height is not None else "", 1000 * (top_h - (grasp[2] - floor_ax)), why_t))
        sy_kind = getattr(n, "sy_retry", None)                # SY (TASK_231 B): this pick is the object's ONE retry
        if retry_dz(sy_kind):
            grasp[2] += retry_dz(sy_kind)
            n.grasp_tip_z = grasp[2] - G.ZOFF
            mark("PICK", "SY retry after %s: fingertips %.0f mm higher" % (sy_kind, 1000 * retry_dz(sy_kind)))
        p_pre, p_grasp = ik_tip(picker, [grasp[0], grasp[1], grasp[2] + PK.PRE_UP]), ik_tip(picker, grasp)
        if p_pre is None or p_grasp is None:
            mark("PICK", "no IK solution for the pick at (%.3f, %+.3f): back to LOOK" % (cube_R[0], cube_R[1]))
            n.sy_fail = "no IK for the pick"                  # SY (TASK_231 B)
            return None, cz                                   # v4: look again instead of ABORT
        if REAL and J2_OFFSET:                                # v10 r13 (CJ: "it still goes down too much ... an offset for a motor")
            p_grasp = list(p_grasp)
            p_grasp[1] += J2_OFFSET
            mark("PICK", "servo 2 %+d pulses at the grasp pose (it sags 7-8 below its command: fingertips ~4-5 mm low)" % J2_OFFSET)
        picker.send(p_pre, PK.GRIP_OPEN, PK.T_PRE)           # v4: from the camera-aim pose to pre-grasp
        d_use = down_dir or best_dir or trk_dir or cut_dir    # v11 r1 (2): a whole view first; a cut-off one only if none (r2: + driving in; r4: down look first)
        if d_use is not None:
            cube_yaw_o, cube_long, n.held = d_use[2], d_use[3], d_use[4]
        w = wrist_for_faces(n, None if cube_yaw_o is None else cube_yaw_o - math.degrees(n.yaw), cube_long)
        if w is not None:
            p_pre, p_grasp = list(p_pre), list(p_grasp)
            p_pre[4] = p_grasp[4] = w[0]
            picker.send(p_pre, None, 0.25 + abs(w[1]) / 180.0)
            mark("PICK", "wrist turned %+.0f deg to grip %s (servo 5 -> %.0f) | direction from %s (%s, %.0f mm) | %s" % (
                w[1], "ACROSS the narrow side (long block)" if cube_long else "the faces", w[0],
                d_use[1] if d_use else "-", "whole view" if (down_dir or best_dir or trk_dir) else "CUT-OFF view, no whole view", 1000 * d_use[0] if d_use else 0,
                getattr(n, "wrist_dbg", "")))
        else:
            mark("PICK", "wrist not turned (no cube heading or no TF)")
        q5r = retry_q5(sy_kind, p_grasp[4], getattr(n, "sy_q5", None))   # SY (TASK_231 B): the retry's wrist
        if q5r is not None:
            q5r = max(0.0, min(1000.0, q5r))
            p_pre, p_grasp = list(p_pre), list(p_grasp)
            mark("PICK", "SY retry after %s: wrist %s (servo 5 %.0f -> %.0f)" % (
                sy_kind, "turned 90 deg, jaws across the other side" if sy_kind == "blocked" else "as on the first try",
                p_grasp[4], q5r))
            dq = abs(p_grasp[4] - q5r)
            p_pre[4] = p_grasp[4] = q5r
            picker.send(p_pre, None, 0.25 + dq * 0.24 / 180.0)
        n.sy_q5_used = p_grasp[4]                             # SY: the first try's wrist is remembered for a retry
        widths, q5_first = [], p_grasp[4]                     # v10 r7: jaw width at each grip, the first wrist pulse
        no_turn = getattr(n, "regrip_relooks", 0) >= 1        # SY (TASK_229 c): after one no-touch re-grip, keep the first grip
        if no_turn:
            mark("PICK", "SY: a re-grip already lost this block once: the first grip is kept whatever its width")
        elif getattr(n, "sy_retry", None) is not None:        # SY (TASK_231 B): the retry keeps its planned grip
            no_turn = True
            mark("PICK", "SY retry: this grip is kept whatever its width (no wrist re-grip)")
        for attempt in (1, 2, 3):                             # v10 r4 (3): a 2nd try with the wrist turned 90 deg (r7: a 3rd = back)
            picker.send(p_grasp, None, PK.T_DOWN)
            real = read_arm(n)                                    # v4: does the arm reach the commanded grasp pose?
            if real is None and not REAL and all("joint%d" % i in n.js for i in range(1, 6)):   # v11 r4 (4): sim joint angles
                n.wait(0.3)
                real = [int(round(v)) for v in n.pulses()]
            if real is not None:
                mark("PICK", "grasp pose commanded %s | %s %s | %s - commanded %s" % (
                    [int(round(v)) for v in p_grasp[:5]], "real" if REAL else "sim", [None if v is None else int(v) for v in real],
                    "real" if REAL else "sim", [None if v is None else int(v - c_) for v, c_ in zip(real, p_grasp[:5])]))
            if real is not None and None not in real[1:4] and (                                        # v10 r4 (1);
                    real[1] - (p_grasp[1] - (J2_OFFSET if REAL else 0)) >= BLOCK_D2 or   # r6: held UP only, not sag;
                    p_grasp[3] - real[3] >= BLOCK_D4):                # r13: servo 2 against its command WITHOUT the offset
                picker.send(p_pre, None, 0.4)                 # lift at once, nothing closed
                mark("PICK", "arm BLOCKED on the way down (servo 2 off by %+d, servo 4 by %+d; limits +%d / -%d): it stands "
                     "on something - lifted without closing, back to LOOK" % (
                         int(real[1] - (p_grasp[1] - (J2_OFFSET if REAL else 0))), int(real[3] - p_grasp[3]), BLOCK_D2, BLOCK_D4))
                n.sy_fail = "BLOCKED on the way down"         # SY (TASK_231 B)
                return None, cz
            if getattr(n, "rec", None) is not None:
                f = n.frame(newer_than=n.now(), timeout=1.5, stop_first=False)
                if f is not None:
                    try:
                        tr = n.tfb.lookup_transform("base_footprint", f[1].header.frame_id, Time())
                        Tg, _ = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation))
                    except Exception:  # noqa: BLE001
                        Tg = None
                    cube_R = P.to_robot(n, cube_o)
                    rec(n, "grab", raw=(f[2], f[0], f[1], Tg, None), pose=(n.pos[0], n.pos[1], n.yaw), color=color,
                        cube_R=cube_R, cz=cz, cube_o=cube_o,
                        note="arm at grasp pose; commanded %s real %s" % ([int(round(v)) for v in p_grasp[:5]], real))
            n.holding, n.held_cz = True, cz                       # v9: from here on the jaws may hold a block (help_response)
            n.grip_hold, n.grip_contact = None, None
            if getattr(n, "reader", None) is not None:            # v7 (real robot): close until the jaws touch the block
                has, gp, gt, hold = close_to_contact(n, picker)
                gpre = getattr(n, "grip_pre", None) or (CONTACT_PRE, None)
                mark("PICK", "contact close: %s | real %s | hold command %s | temperature %s C | fast pre-close to %d%s" % (
                    ("jaws on the block (%s)" % n.grip_note) if has else (
                        "NO contact up to %d: nothing in the jaws%s" % (CONTACT_LIMIT, " (%s)" % n.grip_note if n.grip_note else "")) if has is False
                    else "no servo reading, fixed close %d instead" % PK.GRIP_CLOSE, gp, None if hold is None else int(hold), gt,
                    gpre[0], " (the straight-down look's %.0f mm + %.0f)" % (1000 * gpre[1], PRE_MARGIN) if gpre[1] is not None else ""))
                if has is None:
                    picker.send(None, PK.GRIP_CLOSE, PK.T_CLOSE)
                    has, gp, gt = holding(n)
                else:
                    gp = None                                     # (the v5b line below reports the fixed close only)
            else:
                picker.send(None, PK.GRIP_CLOSE, PK.T_CLOSE)
                has, gp, gt = holding(n)                          # v5 r3 HOLDING CHECK after the close
                if gp is None and has is not None:                # v7 r3 (sim)
                    mark("PICK", n.sim_grip_note)
            if gp is not None:
                mark("PICK", "gripper commanded %d | real %s | real - commanded %d | temperature %s C -> %s" % (
                    PK.GRIP_CLOSE, gp, int(gp - PK.GRIP_CLOSE), gt,
                    "holding" if has else "NOTHING in the jaws (closed to within %d of the command)" % GRIP_HOLD_MIN))
            wide = None                                       # v10 r4 (3): width at the touch (r7: every grip, not only
            if has and getattr(n, "grip_contact", None) is not None:   # blocks the camera called long)
                wide = 30.0 + (CONTACT_REF - n.grip_contact) / CONTACT_PER_MM
            step = "keep" if no_turn else wrist_step(attempt, wide, widths)   # SY (TASK_229 c)
            widths.append(wide)
            if attempt > 1 and wide is None:                  # SY (TASK_229 c): no touch on a re-grip (block moved?):
                n.regrip_relooks = getattr(n, "regrip_relooks", 0) + 1   # open, lift, re-detect (as BLOCKED), once per block
                picker.send(None, PK.GRIP_OPEN, 0.4)
                n.holding = False
                picker.send(p_pre, None, 0.4)
                mark("PICK", "SY: re-grip %d touched nothing (widths %s mm): open, lift, back to LOOK to find the block again" % (
                    attempt, " / ".join("n/a" if x is None else "%.0f" % x for x in widths)))
                n.sy_fail = "no touch (re-grip)"              # SY (TASK_231 B)
                return None, cz
            if step == "square":                              # SY (TASK_229 b): keep the turned grip, no wrist back
                mark("PICK", "object is roughly square (%s mm): kept this grip" % (
                    " / ".join("n/a" if x is None else "%.0f" % x for x in widths)))
                break
            if step == "keep":
                if attempt > 1:                               # SY (TASK_229 a): a width may be None -> "n/a"
                    mark("PICK", "jaws touched %s mm apart over the tries: kept this grip (%s mm)" % (
                        " / ".join("%.0f" % x for x in widths if x is not None), "n/a" if wide is None else "%.0f" % wide))
                break
            if step == "back":
                q5 = q5_first
                mark("PICK", "turned grip touched %.0f mm, wider than the first (%.0f mm): open, lift, wrist back (servo 5 %d -> %d), "
                     "grip the first way" % (wide, widths[0], p_grasp[4], q5))
            else:
                q5 = p_grasp[4] + (375 if p_grasp[4] < 500 else -375)   # 90 deg = 375 pulses (0.24 deg per pulse)
                mark("PICK", "jaws touched %.0f mm apart (no narrow side is wider than %.0f mm): gripping along the LONG side - "
                     "open, lift, wrist 90 deg round (servo 5 %d -> %d), again" % (wide, WIDE_MM, p_grasp[4], q5))
            picker.send(None, PK.GRIP_OPEN, 0.4)
            n.holding = False
            picker.send(p_pre, None, 0.4)
            p_pre, p_grasp = list(p_pre), list(p_grasp)
            p_pre[4] = p_grasp[4] = q5
            picker.send(p_pre, None, 0.8)
        if has is False:
            mark("PICK", "%s cube not gripped: jaws open, back to LOOK" % color)
            picker.send(None, PK.GRIP_OPEN, PK.T_CLOSE)
            n.holding = False
            n.sy_fail = "no press" if "no press" in (getattr(n, "grip_note", "") or "") else "no touch"   # SY (TASK_231 B)
            return None, cz
        n.send_nb(p_pre, None, PK.T_LIFT)                     # lift straight up (v7 r4: carry_place waits for it before anything else moves)
        n.regrip_relooks = 0                                  # SY (TASK_229 c): a block is in the jaws: the next block starts afresh
        return True, cz
    finally:
        V.stop_new()
        n.stop()


def pile_front(n, cubes, pose_f, sgn, a_ref):
    """v8: of the blocks seen in ONE camera frame (robot pose pose_f), those in the pile zone (outside the drop-side lane
    line, PILE_BACK behind to PILE_AHEAD ahead of the remembered drop spot a_ref) -> (position along the lane of the
    pile's FRONT edge = the end the robot comes from, number of blocks), or (None, 0). The front edge of a block is its
    centre + half its seen extent along the lane (length, width and direction from block_find)."""
    w = n.lane_o[3]
    front, k = None, 0
    for c in cubes:
        o = to_odom_at(pose_f, c["pos"][:2])
        a, lat = lane_coords(n, o[0], o[1])
        if not (w / 2 + PILE_ZONE[0] < sgn * lat < w / 2 + PILE_ZONE[1] and a_ref - PILE_BACK < a < a_ref + PILE_AHEAD):
            continue
        th = math.radians(c.get("heading_out_deg") or 0.0) + pose_f[2] - n.lane_o[2]
        e = a + 0.5 * (c["length"] * abs(math.cos(th)) + c["width"] * abs(math.sin(th)))
        front, k = (e if front is None else max(front, e)), k + 1
    return front, k


def carry_place(n, picker, color, cz, placed_o, mark):
    """v8: lift (track_pick) -> arm home -> camera turned to the drop location (wheels still) -> drive while the camera
    stays on it (v9 r3: small slow re-aims) and looks for the pile -> the drop spot is PILE_GAP in front of the pile's seen front edge -> stop with
    the turntable beside it -> arm above the spot -> down -> open. Without a sighting: the remembered spot (see the
    header, v8 items 2-3). The big arm moves (home, the first aim, the put-down) are made with the
    wheels stopped (v7 r4); the re-aims while driving are small and slow (v9 r3).
    Returns (ok, drop_o, drop_R)."""
    V, dt = n.vision, 1.0 / CONTROL_HZ
    pos_r = lane_coords(n, *n.pos)[1]
    sgn = DROP_SIDE if DROP_SIDE else (1.0 if pos_r >= 0 else -1.0)   # v7: always the same side (v5b: the nearer line)
    side = "left" if sgn > 0 else "right"
    gyaw, w = n.lane_o[2], n.lane_o[3]
    held = getattr(n, "held", None) or (None, None, False)
    cam_w = (held[1] if held[2] else held[0]) or 0.04         # the camera's width before the grab (gripped width / longer side)
    g = sim_gap(n) if getattr(n, "reader", None) is None else None
    jaw_w = g[0] if g is not None and g[0] - g[1] >= SIM_HOLD_MIN else None   # v9 (sim): the gap the jaws stopped at
    held_half = 0.5 * (jaw_w if jaw_w is not None else cam_w)     # the held block's extent ALONG the row once it is down
    mem_o, g_o = (getattr(n, "pile_front_o", None), getattr(n, "gather_o", None)) if GATHER else (None, None)   # v10 r12
    if mem_o is not None:
        a_mem, why = lane_coords(n, *mem_o)[0] + PILE_GAP + held_half, "in front of the pile as remembered"
    elif g_o is not None:
        a_mem, why = lane_coords(n, *g_o)[0], "the gather spot (first block)"
    else:
        a_mem, why = lane_coords(n, *P.to_odom(n, (TURN_X, 0.0)))[0], "beside the robot" + ("" if not GATHER else " (no gather spot)")
    drop_a, line_lat, fronts = a_mem, None, []                # along the lane; seen line (lane lateral); pile fronts seen, one per frame

    def spot():                                               # drop spot (odom) + base goal: turntable beside the spot, body in the lane
        lat = (sgn * w / 2 if line_lat is None else line_lat) + sgn * (DROP_OUT + PLACE_SHIFT)   # r14: base and drop spot
        return lane_to_odom(n, drop_a, lat), lane_to_odom(n, drop_a - TURN_X, sgn * (lane_limit(n) + PLACE_SHIFT))   # both out

    def behind(pose):                                         # how far BEHIND the turntable the remembered pile front is, seen from pose
        return TURN_X - P.to_robot(_fake(pose), front_ref_o)[0]
    drop_o, (gx, gy) = spot()
    front_ref_o = lane_to_odom(n, a_mem - PILE_GAP - held_half, sgn * (w / 2 + DROP_OUT))
    d0 = drop_a - TURN_X - lane_coords(n, *n.pos)[0]
    mark("PLACE", "carrying the %s cube to the pile outside the %s line: %s, %.2f m %s (robot %+.3f m off centre) | the held "
         "block will take %.0f mm of the row (%s)" % (color, side, why, abs(d0), "back" if d0 < 0 else "ahead", pos_r, 2000 * held_half,
                                                      "jaw gap; the camera said %.0f mm" % (1000 * cam_w) if jaw_w is not None else "camera"))
    n.wait(PK.T_LIFT + 0.1)                                   # v7 r4: the lift track_pick started, wheels still
    picker.send(BOOT, None, max(1.2, max(abs(a - b) for a, b in zip(BOOT, n.pulses())) / CARRY_SPEED))   # arm HOME

    def aim_pose(pose):                                       # v9 r3: (arm pulses that point the camera at the drop location from
        d = P.to_robot(_fake(pose), drop_o)                   # robot pose `pose`, its bearing from the turntable in deg)
        return (G.gaze_pose([d[0] - PILE_LOOK_BACK, d[1] - sgn * PILE_LOOK_IN, cz], n.pulses()),
                math.degrees(math.atan2(sgn * d[1], d[0] - G.AX)))
    look, bear = aim_pose((n.pos[0], n.pos[1], n.yaw))
    j1_lim = math.degrees((G.P_LIM[0][1] - 500) * G.RAD_PER_PULSE)
    if look is not None:                                      # v8: camera to the pile, wheels still
        picker.send(look, None, max(0.8, max(abs(a - b) for a, b in zip(look, n.pulses())) / CARRY_SPEED))
    has, gp, gt = holding(n)
    mark("PLACE", "arm home, then %s; wheels not moved yet%s" % (
        "NO camera pose for the drop location (the arm stays home)" if look is None else
        "the camera turned to the drop location (%.0f deg to the %s)" % (bear, side) if bear <= j1_lim else
        "the camera turned as far back as the turntable goes (%.0f deg; the drop location is at %.0f deg) and follows it as the "
        "base gets closer" % (j1_lim, bear),
        ": " + n.sim_grip_note if gp is None and has is not None else ""))
    if gp is None and has is False:                           # v11 r1 (1) (sim): EMPTY after the lift = the grab failed
        mark("PLACE", "sim: NOTHING in the jaws after the lift - the grab failed: gripper open, back to LOOK (retry)")
        n.holding = False
        n.sy_fail = "dropped after the lift (sim: jaws empty)"
        return None, None, None
    if getattr(n, "obstacles", None) and n.lane_o is not None:   # v11 r3 (3): a bar in the way of the put-down slide?
        ar, lr = lane_coords(n, *n.pos)
        lg = lane_coords(n, gx, gy)[1]
        d_lat = lane_coords(n, *drop_o)[1]
        earlier = [lane_coords(n, *q)[0] for q in placed_o if (lane_coords(n, *q)[1] > 0) == (d_lat > 0)]
        held = getattr(n, "last_pick_o", None)

        def bar_at(a):                                        # the bar whose box the slide at base position a would enter
            for ob in n.obstacles:
                bb = obst_box(n, ob)
                if (bb[0] < a < bb[1] and bb[2] < lg < bb[3]) or _seg_hits_box((a, lr), (a, lg), bb):
                    return bb, ob
            return None

        def search(a, step):                                  # step -1: back, +1: ahead. Base position a or None
            for _ in range(20):
                hit = bar_at(a)
                if hit is not None:
                    a = hit[0][0] - 0.01 if step < 0 else hit[0][1] + 0.01
                    continue
                near = [q for q in earlier if abs(q - (a + TURN_X)) < PLACE_SPACING]
                if near:
                    a = (min(near) - PLACE_SPACING - TURN_X - 0.005) if step < 0 else (max(near) + PLACE_SPACING - TURN_X + 0.005)
                    continue
                return a if abs(a - ar) <= BAR_BACK_MAX else None
            return None

        hit0 = bar_at(drop_a - TURN_X)
        if hit0 is not None:
            a_b, a_f = search(drop_a - TURN_X, -1), search(drop_a - TURN_X, +1)
            if a_f is not None:                               # ahead: no remembered open object in the body's way
                for e in mem_open(n):
                    if held is not None and math.hypot(e["o"][0] - held[0], e["o"][1] - held[1]) < 0.05:
                        continue                              # (the block in the jaws)
                    ea, el = mem_lane(n, e)
                    if ar - 0.03 < ea < a_f + P.FRONT + 0.03 and abs(el - lr) < HALF_W + 0.03:
                        a_f = None
                        break
            opts = [a for a in (a_b, a_f) if a is not None]
            if opts:
                a_new = min(opts, key=lambda a: abs(a - ar))
                drop_a = a_new + TURN_X
                drop_o, (gx, gy) = spot()
                mark("PLACE", "bar (%s) beside the put-down slide: %s %.2f m along the lane first, then the slide (back: %s, ahead: %s)" % (
                    hit0[1]["why"], "backing up" if a_new < ar else "driving ahead", abs(a_new - ar),
                    "none" if a_b is None else "%.2f m" % (ar - a_b), "none" if a_f is None else "%.2f m" % (a_f - ar)))
                bx_, by_ = lane_to_odom(n, a_new, lr)
                drive(n, bx_, by_, n.lane_o[2], slow=True)
            else:
                mark("PLACE", "bar (%s) beside the put-down slide, but no clear spot within %.2f m back or ahead: putting down here" % (
                    hit0[1]["why"], BAR_BACK_MAX))
    b0 = behind((n.pos[0], n.pos[1], n.yaw))
    t0, seen_stamp, line_note, lost, xy0 = time.monotonic(), None, "", False, (n.pos[0], n.pos[1])
    looked, n_frames = False, 0
    min_err, passed, quiet = float("inf"), False, False       # v10 r9: closest so far, went past the spot, camera paused
    goal_last = (gx, gy)                                      # v10 r10
    short = None                                              # v11 r9 (2): the slide's shortfall (odom) if a detour is refused
    aim_end, t_aim, n_aims = n.now(), n.now(), 0              # v9 r3: frames before aim_end (node clock) show a moving camera
    V.start_new()
    try:
        while time.monotonic() - t0 < TRACK_MAX_S:
            n.det_refused = False
            err = vel_toward(n, gx, gy, gyaw, lim_extra=PLACE_SHIFT)   # v7 r4: the arm stays where it is (r14: slide PLACE_SHIFT further)
            if n.det_refused:                                 # v11 r9 (2): no way round: put down from here
                short = (gx - n.pos[0], gy - n.pos[1])
                break
            if err < CARRY_QUIET and not quiet:               # v10 r9: the last cm: the wheel loop gets the Pi to itself
                V.stop_new()
                quiet = True
            min_err = min(min_err, err)
            if min_err < PASS_NEAR and err > min_err + PASS_GROW:   # v10 r9: it went PAST the spot (real 2026-12-05 09:33:
                passed = True                                 # hunted across the left line for 15 s): stop and put down here
                break
            if not lost and getattr(n, "reader", None) is None:   # (sim) where in the drive does the block leave the jaws?
                g = sim_gap(n)
                if g is not None and g[0] - g[1] < SIM_HOLD_MIN:
                    lost = True
                    mark("PLACE", "sim: the block LEFT the jaws %.3f m into the drive (jaws now %.1f mm apart)" % (
                        math.hypot(n.pos[0] - xy0[0], n.pos[1] - xy0[1]), 1000 * g[0]))
                    n.holding = False                         # v11 r1 (1) (sim): the carry failed -> back to LOOK (retry)
                    n.sy_fail = "dropped during the carry (sim: jaws empty)"
                    return None, None, None
            new, L = None, V.latest
            if L is not None and L[0] != seen_stamp:
                seen_stamp = L[0]
                new = (L[1], L[2], L[0])
            if look is not None and n.now() >= aim_end and n.now() - t_aim > CARRY_AIM_EVERY:   # v9 r3: keep the camera on the drop location
                t_aim = n.now()
                want = aim_pose((n.pos[0], n.pos[1], n.yaw))[0]
                far = 0.0 if want is None else max(abs(x - y) for x, y in zip(want[:4], n.pulses()[:4]))
                if far >= CARRY_AIM_MIN:
                    dur = max(AIM_DUR, far / CARRY_SPEED)
                    n.send_nb(want, None, dur)
                    aim_end, n_aims = n.now() + dur + ARM_SETTLE, n_aims + 1
            b_now = behind((n.pos[0], n.pos[1], n.yaw))
            if mem_o is not None and look is not None and not fronts and not looked and PILE_VIEW[0] <= b_now <= PILE_LOOK_AT:
                looked = True                                 # v8: no frame showed the pile so far -> one still look from here
                V.stop_new()
                n.stop()
                n.wait(max(0.0, aim_end - n.now()))           # v9 r3: a re-aim under way ends first
                lane_keep = n.lane_o                          # v10 r10: the drop spot is stored in THIS lane's coordinates;
                r2 = n.look()                                 # stop + settle + a frame taken NOW
                n.lane_o = lane_keep                          # a look with the camera turned back must not move it (09:38)
                if not quiet:                                 # v10 r9
                    V.start_new()
                new = ((n.pos[0], n.pos[1], n.yaw), r2, n.now()) if r2 else None
                mark("PLACE", "pile not seen while driving (%d frame(s) in range): stopped %.2f m before the drop position for "
                     "a still look%s" % (n_frames, err, "" if r2 else " - NO frame"))
            if new is not None and new[2] >= aim_end:         # v9 r3: not while the camera was being re-aimed
                pose_f, res = new[0], new[1]
                d_f = P.to_robot(_fake(pose_f), drop_o)       # the lane line beside the drop spot, as seen in this frame
                pt, dr = side_line_now(n, sgn)
                la, lb = P.to_robot(_fake(pose_f), pt), P.to_robot(_fake(pose_f), (pt[0] + 0.3 * dr[0], pt[1] + 0.3 * dr[1]))
                pred_y = la[1] + (d_f[0] - la[0]) * (lb[1] - la[1]) / max(1e-6, lb[0] - la[0])
                best = None
                for ln in lane_lines_all(res[0]):
                    y = y_at(ln, d_f[0])
                    if abs(y - pred_y) < LINE_GATE and (best is None or abs(y - pred_y) < abs(best - pred_y)):
                        best = y
                if best is not None:
                    line_lat = lane_coords(n, *to_odom_at(pose_f, (d_f[0], best)))[1]
                    line_note = " | %s line seen at %+.3f m" % (side, best)
                if look is not None and PILE_VIEW[0] <= behind(pose_f) <= PILE_VIEW[1]:   # v8: the pile, if this frame shows it
                    n_frames += 1
                    f, k = pile_front(n, res[1], pose_f, sgn, a_mem)
                    if f is not None:
                        fronts.append(f)
                        est = sorted(fronts)[-2] if len(fronts) >= 3 else max(fronts)   # the largest but one: a single odd frame does not decide
                        if len(fronts) == 1:
                            mark("PLACE", "pile in sight %.2f m before the drop position: %d block(s), front edge %+.0f mm from "
                                 "where it was remembered" % (err, k, 1000 * (f - (a_mem - PILE_GAP - held_half))))
                        drop_a = est + PILE_GAP + held_half
                drop_o, (gx, gy) = spot()
                if math.hypot(gx - goal_last[0], gy - goal_last[1]) > GOAL_MOVED:   # v10 r10: a new goal: the pass rule
                    min_err = float("inf")                    # starts again (09:38: a goal jump read as "went past")
                goal_last = (gx, gy)
            if err < PLACE_TOL:
                break
            time.sleep(dt)
        V.stop_new()
        n.stop()
        if short is not None:                                 # v11 r9 (2): same reach as at the spot -> the block
            drop_o = (drop_o[0] - short[0], drop_o[1] - short[1])   # lands this much nearer the line
            mark("PLACE", "DETOUR refused during the put-down slide: putting down from here, %.0f mm short of the slide's "
                 "end (the block lands that much nearer the line)" % (1000 * math.hypot(*short)))
        if passed:                                            # v10 r9
            line_note += " | the base went past its spot: stopped %.0f mm from it (closest %.0f mm)" % (1000 * err, 1000 * min_err)
        mark("PLACE", "at the pile. Drop spot %s%s" % (
            "from the CAMERA: pile front seen in %d frame(s)%s, drop spot %+.0f mm along the lane from the remembered one" % (
                len(fronts), " (still look)" if looked else " while driving", 1000 * (drop_a - a_mem)) if fronts else
            "from MEMORY (%s)" % ("first block: no pile yet" if mem_o is None else "no camera pose for the pile" if look is None
                                  else "the carry started too close to see the pile's front" if b0 < PILE_VIEW[0]
                                  else "the pile was NOT seen by the camera, %d frame(s) in range" % n_frames),
            " | camera re-aimed %d time(s) on the way" % n_aims + line_note))
        has, gp, gt = holding(n)                              # v5 r3 HOLDING CHECK before the place
        if gp is None and has is not None:                    # v7 r3 (sim): log only, as on the real robot
            mark("PLACE", "before the put-down: " + n.sim_grip_note)
        if gp is not None:                                    # v5 r4: LOG ONLY. r3 (2026-11-22) aborted here 3 times with the cube
            # still in the jaws: with a cube the gripper read 13-31 below the command right after closing but only 2-5 below
            # a few seconds later (the cube settles between the jaws), so this reading cannot tell a light hold from empty
            # jaws - and the abort opened the gripper on the way home, dropping the cube in the lane.
            hc = getattr(n, "grip_hold", None) or PK.GRIP_CLOSE   # v10 r3: the real hold command
            mark("PLACE", "gripper real %s (command %d, %d below: %s) at the lane edge (log only)" % (
                gp, hc, int(hc - gp), "still pressing" if hc - gp >= PRESS_LAG else "NOT pressing"))
            n.sy_carry_np = hc - gp < PRESS_LAG               # SY (TASK_231 B): checked after the put-down (lost in the carry?)
        if LINE_CHECK:
            # v5 r3 LINE CHECK (CJ: it just swerves and drops): the camera never saw the line while carrying (a frame takes
            # 3-4 s on the Pi), so the drop spot was the remembered lane. Now: robot still at the lane edge, camera aimed at
            # the drop spot, ONE fresh frame; the cube goes DROP_OUT beyond the line SEEN in it (as the --steps mode does).
            d_R = P.to_robot(n, drop_o)
            r2 = n.look() if n.aim((d_R[0], d_R[1], cz)) else None
            if r2:
                d_R = P.to_robot(n, drop_o)
                pt, dr = side_line_now(n, sgn)
                la, lb = P.to_robot(n, pt), P.to_robot(n, (pt[0] + 0.3 * dr[0], pt[1] + 0.3 * dr[1]))
                pred_y = la[1] + (d_R[0] - la[0]) * (lb[1] - la[1]) / max(1e-6, lb[0] - la[0])
                best = None
                for ln in lane_lines_all(r2[0]):
                    y = y_at(ln, d_R[0])
                    if abs(y - pred_y) < LINE_GATE and (best is None or abs(y - pred_y) < abs(best - pred_y)):
                        best = y
                if best is not None:
                    drop_o = P.to_odom(n, (d_R[0], best + sgn * DROP_OUT))
                    line_note = " | %s line SEEN at %+.3f m in a still look (remembered %+.3f)" % (side, best, pred_y)
                else:
                    line_note = " | %s line NOT seen in the still look (expected at %+.3f m): drop spot from the remembered lane" % (side, pred_y)
            else:
                line_note = " | no still look (camera could not be aimed at the drop spot, or no frame): drop spot from the remembered lane"
            mark("PLACE", "line check%s" % line_note)
            rec(n, "place_look", raw=getattr(n, "_last_look_raw", None) if r2 else None, pose=(n.pos[0], n.pos[1], n.yaw),
                color=color, cube_R=P.to_robot(n, drop_o), cz=cz, cube_o=drop_o, note=line_note.strip(" |"))
        drop_R = P.to_robot(n, drop_o)
        for out in (DROP_OUT, 0.060, 0.045):                 # straight down from where the arm already is (SY: fallbacks were 0.035, 0.030)
            R2 = np.array([drop_R[0], drop_R[1] - sgn * (DROP_OUT - out)])
            tz = getattr(n, "grasp_tip_z", None)              # v10 r5: RELEASE_DROP above the height it was gripped at
            tip = [R2[0] - G.AX, R2[1], (tz + G.ZOFF + RELEASE_DROP) if tz is not None else
                   cz + G.ZOFF - PK.GRASP_BELOW + PK.RELEASE_ABOVE]
            p_put = ik_tip(picker, tip, PK.PITCH, PK.PITCH_RANGE)
            if p_put is not None:
                n.help_busy = True                            # v9: a HELP call does not interrupt the put-down (released below)
                p_put = list(p_put[:4]) + [500]               # v8: wrist straight -> the jaws close ALONG the lane (header, v8 item 4)
                p_pre2 = ik_tip(picker, [tip[0], tip[1], tip[2] + PK.PRE_UP], PK.PITCH, PK.PITCH_RANGE)
                if p_pre2 is not None:                        # v7 r4: base stopped; from the carry pose to above the spot first
                    p_pre2 = list(p_pre2[:4]) + [500]
                    picker.send(p_pre2, None, max(0.8, max(abs(a - b) for a, b in zip(p_pre2, n.pulses())) / CARRY_SPEED))
                picker.send(p_put, None, max(T_PUT, max(abs(a - b) for a, b in zip(p_put, n.pulses())) / CARRY_SPEED))
                picker.send(None, PK.GRIP_OPEN, T_RELEASE)
                n.holding = False
                p_up = ik_tip(picker, [tip[0], tip[1], tip[2] + LIFT_CLEAR], PK.PITCH, PK.PITCH_RANGE) or \
                    ik_tip(picker, [tip[0], tip[1], tip[2] + PK.PRE_UP], PK.PITCH, PK.PITCH_RANGE)
                if p_up is not None:                          # straight up, clear of the cube, THEN home (caller)
                    picker.send(list(p_up[:4]) + [500], None, T_CLEAR)
                else:
                    mark("PLACE", "no IK for the vertical lift - going home from the cube (check for a bump)")
                mark("PLACE", "put down at (%.3f, %+.3f), %.3f m beyond the line, jaws lifted clear%s" % (
                    R2[0], R2[1], out + PLACE_SHIFT, line_note))
                n.help_busy = False                           # v9
                a_put, lat_put = lane_coords(n, *P.to_odom(n, R2))
                n.pile_front_o = lane_to_odom(n, a_put + held_half, lat_put)   # v8: remembered front edge of the pile (odom)
                return True, P.to_odom(n, R2), R2
            mark("PLACE", "no IK at %.3f m beyond the line: trying closer" % (out + PLACE_SHIFT))
        return False, drop_o, drop_R
    finally:
        V.stop_new()
        n.stop()


def cruise(n, mark, start):
    """v2 CRUISE (v4: cube distance from the CURRENT pose, see VERSION v4): wheels commanded at CONTROL_HZ from the
    newest processed frame (vision thread); heads for the nearest in-lane cube, slows near it (never below V_SLOW); returns ('cube'|'target'|'lost'|'travel'|'timeout', note)."""
    V, dt = n.vision, 1.0 / CONTROL_HZ
    last_ok, seen_stamp, last_note, t0, cmd = time.monotonic(), None, 0.0, time.monotonic(), Twist()
    mem_start = tuple(n.pos)                                  # where the robot last had a fresh lane frame
    tgt = None                                                # v4: (colour, odom xy, z) of the cube being driven to
    age = float("nan")                                        # v4: vision age (s) of the newest frame
    frame_xy = tuple(n.pos)                                   # v5: where the newest processed frame was taken (start: the still LOOK just before)
    V.start_new()
    try:
        while time.monotonic() - t0 < CRUISE_MAX_S:
            check_help(n)                                     # v9
            if np.linalg.norm(np.array(n.pos) - start) > MAX_TRAVEL:
                return "travel", "travelled more than %.1f m" % MAX_TRAVEL
            L = V.latest
            if L is not None and L[0] != seen_stamp:
                seen_stamp, pose_f, (lane, cubes, T_out) = L
                age = n.now() - seen_stamp
                frame_xy = (pose_f[0], pose_f[1])              # v5
                if lane.get("lane_ok") and lane.get("lane_width") is not None:
                    last_ok = time.monotonic()
                    n.remember_lane(lane, pose_f)             # v5b: with the pose at the frame's time (v5: the pose now)
                    if SY_MEM:                                # SY (TASK_231 A): a skipped object is never a target again
                        cubes = mem_unskipped(n, cubes, pose_f)
                    target, _ = pick_cube(lane, cubes, T_out)
                    off, head = lane["lane_offset"], math.radians(lane["lane_heading_deg"])
                    lim, tx = lane_limit(n), lane.get("target_x")
                    if target is not None:                    # v4: into odometry with the pose AT the frame's time
                        tgt = (target["color"], to_odom_at(pose_f, target["pos"][:2]), target["pos"][2])
                    else:
                        tgt = None
                    if tx is not None and tx < PARK_SEE and target is None:
                        return "target", "purple line %.2f m ahead" % tx
                    if tgt is not None:                       # lateral aim from the cube's position NOW
                        cy = P.to_robot(n, tgt[1])[1]
                        desired = max(-lim, min(lim, cy - off))
                    else:
                        desired = 0.0
                    ey = desired + off
                    cmd = Twist()
                    cmd.linear.x = V_CRUISE
                    cmd.linear.y = max(-VY_MAX, min(VY_MAX, K_LAT * ey))
                    cmd.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * head))
            cx_now = P.to_robot(n, tgt[1])[0] if tgt is not None else None   # v4: cube distance from the pose NOW
            if cx_now is not None and cx_now <= HANDOFF_X + 0.03:
                n.cube_handoff = tgt
                rec(n, "handoff", pose=pose_f, color=tgt[0], cube_R=P.to_robot(n, tgt[1]), cz=tgt[2], cube_o=tgt[1],
                    note="cube %.3f m now, vision age %.2f s" % (cx_now, age))
                return "cube", "%s cube at %.2f m now (vision age %.2f s)" % (tgt[0], cx_now, age)
            if time.monotonic() - last_note > 2.0 and seen_stamp is not None:
                last_note = time.monotonic()
                blind_now = math.hypot(n.pos[0] - frame_xy[0], n.pos[1] - frame_xy[1])
                mark("CRUISE", "vx %.2f vy %+.2f wz %+.2f | vision age %.2f s | %.2f m since the newest frame%s | %s" % (
                    cmd.linear.x, cmd.linear.y, cmd.angular.z, age, blind_now,
                    " (WAITING for the camera)" if blind_now > BLIND_MAX else "",
                    ("%s cube at %.2f m now" % (tgt[0], cx_now)) if tgt is not None else "no cube in the lane"))
            if seen_stamp is None or time.monotonic() - last_ok > 0.5:    # no fresh lane: the remembered one
                if n.lane_o is None or np.linalg.norm(np.array(n.pos) - np.array(mem_start)) > LANE_MEMORY:
                    if time.monotonic() - last_ok > LOST_S:
                        return "lost", "no good lane frame for %.1f s and %.2f m on memory" % (LOST_S, LANE_MEMORY)
                    cmd = Twist()                                # stop, wait for the camera
                else:
                    lat = lane_coords(n, *n.pos)[1]
                    cmd = Twist()
                    cmd.linear.x = V_MEMORY
                    cmd.linear.y = max(-VY_MAX, min(VY_MAX, K_LAT * (-lat)))
                    cmd.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * S.wrap(n.lane_o[2] - n.yaw)))
            else:
                mem_start = tuple(n.pos)
            if cx_now is not None and cmd.linear.x > 0:       # v4: slow down from the distance NOW (any mode)
                cmd.linear.x = min(cmd.linear.x, max(V_SLOW, V_CRUISE * (cx_now - HANDOFF_X) / SLOW_DIST))
            if getattr(n, "obstacles", None) and n.lane_o is not None and cmd.linear.x > 0:   # v10: obstacle ahead?
                ar_ = lane_coords(n, *n.pos)[0]
                wx, wy, det = detour_goal(n, *lane_to_odom(n, ar_ + 0.6, 0.0))
                if det is not None and det[0] == 0.0:         # SY (TASK_231 D): detour refused: stop, the main loop aborts
                    return "blocked", "an obstacle blocks the lane and going round it would take the body outside the line"
                if det is not None:
                    note_detour(n, det)
                    c_, s_ = math.cos(n.yaw), math.sin(n.yaw)
                    ex, ey = wx - n.pos[0], wy - n.pos[1]
                    bx, by = c_ * ex + s_ * ey, -s_ * ex + c_ * ey
                    dw = max(1e-6, math.hypot(bx, by))
                    cmd = Twist()
                    cmd.linear.x, cmd.linear.y = V_TRACK * bx / dw, V_TRACK * by / dw
                    cmd.angular.z = max(-WZ_MAX, min(WZ_MAX, K_HEAD * S.wrap(n.lane_o[2] - n.yaw)))
            if math.hypot(n.pos[0] - frame_xy[0], n.pos[1] - frame_xy[1]) > BLIND_MAX:
                n.cmd.publish(Twist())                        # v5 BLIND GUARD: too far past the newest frame: wait for the camera
            else:
                n.cmd.publish(cmd)                            # keep the wheels fed at CONTROL_HZ
            time.sleep(dt)
        return "timeout", "cruise longer than %.0f s" % CRUISE_MAX_S
    finally:
        V.stop_new()
        n.stop()


def cam_pose(n, d):
    """v10 r8: (T base_footprint <- camera optical frame at the frame's time, T base_link <- base_footprint) or None"""
    try:
        try:
            tr = n.tfb.lookup_transform("base_footprint", d.header.frame_id, Time.from_msg(d.header.stamp))
        except Exception:  # noqa: BLE001
            tr = n.tfb.lookup_transform("base_footprint", d.header.frame_id, Time())
        to = n.tfb.lookup_transform("base_link", "base_footprint", Time())
    except Exception:  # noqa: BLE001
        return None
    T, _ = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation))
    return T, quat_to_T(to.transform.translation, to.transform.rotation)


def see_cow(n, r, d, src, max_range=None):
    """v10 r8 (CJ: "find the cow and locate the victim"): cow_find.find_cow on one full-size still frame (depth: 4.5-15 cm
    tall, 4-22 cm long; colour: white). Remembers it in odometry (n.cow_o, n.cow_t) and logs it when new or moved
    COW_MOVED. Returns the cow (base_link 'pos') or None."""
    tp = cam_pose(n, d)
    if tp is None:
        return None
    try:
        cow, _ = find_cow(img_to_np(r), img_to_np(d), np.array(n.cinfo.k, float).reshape(3, 3), tp[0], d.encoding,
                          T_out_base=tp[1], **({} if max_range is None else {"max_range": max_range}))
    except Exception as e:  # noqa: BLE001
        print("cow finder:", e)
        return None
    if cow is None:
        return None
    stamp = d.header.stamp.sec + d.header.stamp.nanosec * 1e-9
    o = to_odom_at(n.pose_at(stamp), cow["pos"][:2])
    old = getattr(n, "cow_o", None)
    n.cow_o, n.cow_t = (float(o[0]), float(o[1])), stamp
    if old is None or math.hypot(o[0] - old[0], o[1] - old[1]) > COW_MOVED:
        getattr(n, "mark", lambda s_, t_: print(s_, t_))("COW", "%s the cow in the %s: odom (%.2f, %+.2f), %.2f m from base_link "
            "at %+.0f deg | top %.0f mm, %.0f x %.0f mm, white %.2f" % (
                "found" if old is None else "moved:", src, o[0], o[1], math.hypot(cow["pos"][0], cow["pos"][1]),
                math.degrees(math.atan2(cow["pos"][1], cow["pos"][0])), 1000 * cow["height"], 1000 * cow["length"],
                1000 * cow["width"], cow["white"]))
    return cow


def not_cow(n, cubes, pose):
    """v10 r8: the detections (base_link; pose = robot odom pose at the frame) that are not the remembered cow"""
    c = getattr(n, "cow_o", None)
    if c is None:
        return cubes
    return [b for b in cubes if math.hypot(*(to_odom_at(pose, b["pos"][:2]) - np.array(c))) >= COW_CLEAR]


def cow_sweep(n, picker, mark):
    """v10 r8: HELP and the cow never seen: survey pose, turntable stepped through COW_SWEEP, a still look at each,
    until the cow is seen. Returns its odom (x, y) or None."""
    for j1 in COW_SWEEP:
        j1 = min(max(j1, G.P_LIM[0][0]), G.P_LIM[0][1])
        picker.send([j1] + SURVEY[1:], None, 1.5)
        f = n.frame()
        if f is not None and see_cow(n, f[0], f[1], "HELP sweep (turntable %d)" % j1, SURVEY_RANGE) is not None:
            return n.cow_o
    mark("HELP", "sweep done (%d looks): the cow was not seen" % len(COW_SWEEP))
    return None


def survey(n, mark):
    """v7: boot-pose look (the lane), then one still look from the SURVEY pose -> every block, sorted by where it
    lies relative to the remembered lane; arm back to the boot pose. The count is an estimate (far blocks rest on
    few depth points). Returns {"lane": n, "right": n, "left": n, "blocks": [(where, along, across), ...]} or None."""
    r = n.look()
    if r is None or n.lane_o is None:
        mark("SURVEY", "no lane with both lines from the boot pose: no count")
        return None
    PK.Picker(n).send(SURVEY, None, 1.5)
    f = n.frame()
    out = None
    if f is not None:
        try:
            d = f[1]
            try:
                tr = n.tfb.lookup_transform("base_footprint", d.header.frame_id, Time.from_msg(d.header.stamp))
            except Exception:  # noqa: BLE001
                tr = n.tfb.lookup_transform("base_footprint", d.header.frame_id, Time())
            to = n.tfb.lookup_transform("base_link", "base_footprint", Time())
            T, _ = to_optical(quat_to_T(tr.transform.translation, tr.transform.rotation))
            T_out = quat_to_T(to.transform.translation, to.transform.rotation)
            rec(n, "survey", raw=(f[2], f[0], f[1], T, T_out), pose=n.pose_at(f[2]), color="block",   # v11 r9 (4)
                note="survey look")
            blocks, _ = find_blocks(img_to_np(d), np.array(n.cinfo.k, float).reshape(3, 3), T, d.encoding,
                                    T_out_base=T_out, out_frame="base_link", max_range=SURVEY_RANGE)
            cow = see_cow(n, f[0], d, "survey look", SURVEY_RANGE)   # v10 r8: the cow is not debris
            if cow is not None:
                blocks = [b for b in blocks if math.hypot(b["pos"][0] - cow["pos"][0], b["pos"][1] - cow["pos"][1]) >= COW_CLEAR]
            else:
                mark("SURVEY", "the cow is not in the survey look")
            half = n.lane_o[3] / 2
            out = {"lane": 0, "right": 0, "left": 0, "obstacle": 0, "blocks": []}
            n.survey_lane_o = []                                # v10
            for b in blocks:
                o = P.to_odom(n, b["pos"][:2])
                along, lat = lane_coords(n, o[0], o[1])
                where = "lane" if abs(lat) < half else ("left" if lat > 0 else "right")
                bar = b["length"] >= OBST_LEN and b["width"] <= OBST_MAX_W   # v10 r2: long AND narrow
                if max(b["length"], b["width"]) > V9_SIZE_MAX and not bar:
                    continue                                    # r2: dropped, as v9's block_find did
                if where == "lane" and bar:                     # v10
                    add_obstacle(n, o, b["length"], b["width"], (b.get("heading_out_deg") or 0.0) + math.degrees(n.yaw),
                                 "%.0f x %.0f mm" % (1000 * b["length"], 1000 * b["width"]))
                    where = "obstacle"
                elif where == "lane":
                    n.survey_lane_o.append((float(o[0]), float(o[1])))
                    if SY_MEM:                                  # SY (TASK_231 A): every survey object into the memory
                        mem_add(n, o, b.get("color", "block"), b["pos"][2], max(b["length"], b["width"]), "survey")
                if where != "obstacle":                         # v12 r13 (1): the survey into the whole-arena map
                    world_add(n, o, b, None, math.hypot(b["pos"][0], b["pos"][1]))
                out[where] += 1
                out["blocks"].append((where, float(along), float(lat)))
            in_lane_a = [b[1] for b in out["blocks"] if b[0] == "lane"]
            n.gather_o = lane_to_odom(n, min(in_lane_a) - GATHER_BACK, 0.0) if in_lane_a else None   # v7 r2 (odom: the
            # lane's reference point moves with every look, a point in odom does not)
        except Exception as e:  # noqa: BLE001
            mark("SURVEY", "survey look failed: %s: %s" % (type(e).__name__, e))
    else:
        mark("SURVEY", "no camera frame from the survey pose: no count")
    n.boot_pose()
    if out is not None:
        mark("SURVEY", "%d block(s) seen: %d in the lane, %d to its right, %d to its left, %d obstacle(s) | where (along, across the lane, m): %s" % (
            len(out["blocks"]), out["lane"], out["right"], out["left"], out["obstacle"],
            ", ".join("%s (%.2f, %+.2f)" % b for b in out["blocks"]) or "-"))
        if GATHER and getattr(n, "gather_o", None) is not None:   # v10 r12
            mark("SURVEY", "gather spot: outside the %s line, %.2f m before the first block in the lane (odom %.2f, %+.2f)" % (
                "left" if DROP_SIDE >= 0 else "right", GATHER_BACK, n.gather_o[0], n.gather_o[1]))
        if SY_MEM:
            mem_log(n, mark, "after the survey")
        world_png(n, "survey")                                  # v12 r13 (5)
    return out


class HelpCalled(Exception):
    """v9: raised by check_help() where the mission is waiting or driving when a HELP call has arrived"""


def check_help(n):
    """v9: called from every wait (Mission.wait) and every wheel-control loop. A HELP call that is not being handled
    yet ends whatever is running by raising HelpCalled - except during a put-down (help_busy), which finishes first."""
    ev = getattr(n, "help_evt", None)
    if ev is not None and ev.is_set() and not getattr(n, "help_busy", False) and not getattr(n, "rescue_on", False):
        raise HelpCalled()


def help_listener(n):
    """v9 (thread): the HELP call from the keyboard: a line that starts with 'help' (any case) + Enter"""
    for line in sys.stdin:
        if line.strip().lower().startswith("help"):
            n.help_t = time.monotonic()
            n.help_evt.set()
            print("[HELP    ] call received from the keyboard", flush=True)
            return


def voice_listener(n, model_dir):
    """v9 r4 (thread, --voice): records the voice box's USB microphone and sets the HELP call the first time Vosk hears
    "help" (header, v9 item 2c). pyaudio / numpy / vosk are imported here, so runs without --voice never need them."""
    try:
        import json as _json
        import numpy as _np
        import pyaudio
        from vosk import KaldiRecognizer, Model, SetLogLevel
        SetLogLevel(-1)
        rec = KaldiRecognizer(Model(model_dir), 16000, '["help", "[unk]"]')
        p = pyaudio.PyAudio()
        dev = [i for i in range(p.get_device_count()) if p.get_device_info_by_index(i)["maxInputChannels"] > 0
               and "USB PnP" in p.get_device_info_by_index(i)["name"]]
        if not dev:
            print("[HELP    ] --voice: no 'USB PnP' microphone found - keyboard only", flush=True)
            return
        st = p.open(format=pyaudio.paInt16, channels=2, rate=48000, input=True, input_device_index=dev[0],
                    frames_per_buffer=4800)
    except Exception as e:  # noqa: BLE001
        print("[HELP    ] --voice could not start (%s) - keyboard only" % e, flush=True)
        return
    print("[HELP    ] voice: listening for \"help\" (microphone %d)" % dev[0], flush=True)
    while not n.help_evt.is_set():
        a = _np.frombuffer(st.read(4800, exception_on_overflow=False), _np.int16).reshape(-1, 2).mean(1)
        x = a[: len(a) // 3 * 3].reshape(-1, 3).mean(1).astype(_np.int16)   # 48 kHz stereo -> 16 kHz mono
        if rec.AcceptWaveform(x.tobytes()) and "help" in _json.loads(rec.Result()).get("text", "").split():
            n.help_t = time.monotonic()
            n.help_evt.set()
            print("[HELP    ] call received by voice", flush=True)
    st.close()
    p.terminate()


def rescue_target_odom(a):
    """v9: (rescue target (x, y) in odometry, where it came from) or (None, why not). Odometry counts from the start pose,
    so the arena file's target is turned by the start pose stored in the same file (as block_find_once.py does)."""
    if a.target is not None:
        return (float(a.target[0]), float(a.target[1])), "--target"
    if a.real:
        return None, "real robot: give --target X Y (odometry, m from the start pose)"
    if not os.path.exists(a.truth):
        return None, "no arena file at %s" % a.truth
    t = json.load(open(a.truth))
    sx, sy, syaw = t["robot_start_world"]
    c, s = math.cos(math.radians(syaw)), math.sin(math.radians(syaw))
    dx, dy = t["rescue_target_world"][0] - sx, t["rescue_target_world"][1] - sy
    return (c * dx + s * dy, -s * dx + c * dy), "the rescue marker of %s" % os.path.basename(a.truth)


def body_gap(x, y):
    """v9 r2: how far the point (base_link x, y) lies OUTSIDE the robot's outline, m (0 = above the robot)"""
    return math.hypot(max(x - P.FRONT, -BODY_BACK - x, 0.0), max(abs(y) - HALF_W, 0.0))


def held_point(Pp):
    """v9 r2: (centre of a block in the jaws, base_link xyz; fingertip height above the floor) for arm pulses Pp (gaze.py model)"""
    F5 = G._frames(Pp)[4]
    tip = G._toR(F5[:3, 3] + G.L_TOOL * F5[:3, 2])
    return tip - PK.GRASP_BELOW * F5[:3, 2], float(tip[2]) + BASE_UP


def drop_plan(n, held_r, side=None):
    """v9 r2 (CJ: "just drop it ... if robot's body is in the way, plan the movement which is fastest to drop without
    falling on to robot's body"). held_r = half the held block's longest side.
    Returns (pose, seconds, gap, drop point): pose None = the block is already held_r + DROP_MARGIN outside the robot's
    outline, open the jaws here. Else the arm pose (pulses 1-5) with the SMALLEST largest-servo change (= the shortest
    move, all servos move together) at which it is: servos 1-4 each -r / 0 / +r from now, r growing in steps of 20;
    among the poses of the first r that works, the one farthest from the outline. A pose is skipped if it leaves the
    joint limits, ends with the fingertips under 0.08 m, or on the way there (3 points) the block is over the body
    with the fingertips lower than BODY_TIP_MIN (or than they are now, if that is lower). None if no pose works."""
    cur = n.pulses()
    need = held_r + DROP_MARGIN
    c0, h0 = held_point(cur)
    g0 = body_gap(c0[0], c0[1])

    def beside(c):                                            # v12 r1 (4): side = +1 / -1: beside the body on that side
        return side is None or (c[1] * side > 0 and abs(c[1]) >= HALF_W + need)   # r6: r4's "not ahead of the bumper" removed
    if g0 >= need and beside(c0):
        return None, 0.0, g0, c0
    h_min = min(BODY_TIP_MIN, h0) - 0.005
    for r in range(20, 501, 20):
        best = None
        for d in itertools.product((-r, 0, r), repeat=4):
            if not any(d):
                continue
            Pp = [cur[i] + d[i] for i in range(4)] + [cur[4]]
            if any(not (lo <= Pp[i] <= hi) for i, (lo, hi) in enumerate(G.P_LIM[:4])):
                continue
            c, h = held_point(Pp)
            g = body_gap(c[0], c[1])
            sc = g if side is None else abs(c[1])            # v12 r1 (4): beside -> as far out to the side as it goes
            if g < need or h < 0.08 or not beside(c) or (best is not None and sc <= best[3]):
                continue
            for k in (0.25, 0.5, 0.75):
                ck, hk = held_point([cur[i] + k * (Pp[i] - cur[i]) for i in range(5)])
                if body_gap(ck[0], ck[1]) < need and hk < h_min:
                    break
            else:
                best = (g, Pp, c, sc)
        if best is not None:
            return best[1], max(0.2, r / HELP_SPEED), best[0], best[2]
    return None


def help_response(n, picker, mark, target_o):
    """v9 STAGE B (header, v9 item 2): stop -> a held block is dropped clear of the robot (r2, drop_plan) -> arm home ->
    camera toward the rescue target (arm only) -> one still look. The base does not move in here."""
    n.help_busy = True                                        # the response itself is not interrupted
    n.stop()
    n.vision.stop_new()
    n.send_nb(n.pulses(), None, 0.2)                          # the arm stops where it is
    mark("HELP", "HELP call %.1f s ago: wheels stopped, arm stopped where it was%s" % (
        time.monotonic() - getattr(n, "help_t", time.monotonic()), " | the jaws may hold a block" if getattr(n, "holding", False) else ""))

    def slow(Pp, least):                                      # arm moves with a block in the jaws: CARRY_SPEED at most
        return max(least, max(abs(x - y) for x, y in zip(Pp[:4], n.pulses()[:4])) / CARRY_SPEED)
    still = False                                             # a block is still in the jaws at the end
    dropped = False                                           # v12 r4: a held block was let go in here
    held = getattr(n, "held", None) or (None, None, False)
    plan = None
    if getattr(n, "holding", False):                          # v12 r1 (4): beside the body, nearer lane line's side first
        hr = 0.5 * max([v for v in held[:2] if v] or [0.06])
        lr = lane_coords(n, *n.pos)[1] if n.lane_o is not None else 0.0
        first = 1.0 if lr >= 0 else -1.0
        for sd in (first, -first, None):
            plan = drop_plan(n, hr, sd)
            if plan is not None:
                mark("HELP", "drop: %s" % ("beside the robot, on the %s" % ("left" if sd > 0 else "right") if sd is not None
                                          else "NO pose beside the robot on either side: the nearest pose clear of the body"))
                break
    if not getattr(n, "holding", False):
        n.wait(0.3)                                           # (the arm stop above)
    elif plan is not None:                                    # v9 r2: just drop it, clear of the robot's body
        pose, dur, gap, c = plan
        n.help_drop = (P.to_odom(n, (float(c[0]), float(c[1]))), 0.5 * max([v for v in held[:2] if v] or [0.03]))   # v12 r4
        if pose is None:
            picker.send(n.pulses(), GRIP_OPEN, T_RELEASE)     # the arm holds its pose, the jaws open
            mark("HELP", "block dropped where the jaws were: (%.2f, %+.2f) from base_link, %.0f mm outside the robot's outline" % (
                c[0], c[1], 1000 * gap))
        else:
            far = max(abs(x - y) for x, y in zip(pose[:4], n.pulses()[:4]))
            picker.send(pose, None, dur)
            picker.send(None, GRIP_OPEN, T_RELEASE)
            mark("HELP", "the robot's body was under the block: shortest arm move clear of it (largest servo change %.0f pulses, "
                 "%.2f s), then dropped at (%.2f, %+.2f) from base_link, %.0f mm outside the robot's outline" % (
                     far, dur, c[0], c[1], 1000 * gap))
        n.holding = False
        dropped = True
        n.wait(HELP_FALL)
    else:                                                     # no pose clear of the body found: the careful put-down in front (r1)
        cz = getattr(n, "held_cz", None)
        cz = G.CUBE_Z if cz is None else cz
        put = [GRASP_X - G.AX, 0.0, cz + G.ZOFF - PK.GRASP_BELOW + PK.RELEASE_ABOVE]
        picker.send(BOOT, None, slow(BOOT, 1.2))          # home first: the proven way out of every carry pose
        p_pre, p_put = ik_tip(picker, [put[0], put[1], put[2] + PK.PRE_UP]), ik_tip(picker, put)
        if p_pre is None or p_put is None:
            still = True
            mark("HELP", "no IK to put the block down in front of the robot: it stays in the jaws")
        else:
            picker.send(p_pre, None, slow(p_pre, 0.8))
            picker.send(p_put, None, slow(p_put, T_PUT))
            picker.send(None, GRIP_OPEN, T_RELEASE)
            n.holding = False
            picker.send(p_pre, None, T_CLEAR + 0.2)       # straight up, clear of the block
            mark("HELP", "held block put down %.3f m straight in front of the robot (odom %.2f, %+.2f), jaws lifted clear" % (
                GRASP_X, *P.to_odom(n, (GRASP_X, 0.0))))
    if not dropped:                                           # v12 r4 (CJ): after a drop no home pose - straight to the cow look
        picker.send(BOOT, None if still else GRIP_OPEN, slow(BOOT, 1.2) if still else 1.2)
    src = "the given direction (--target / arena file: stands in for the sound direction)"
    if target_o is not None:                                  # v12 r6 (2): only the DIRECTION is taken as known
        t_R0 = P.to_robot(n, target_o)
        b0 = math.atan2(t_R0[1], t_R0[0] - G.AX)
        j1 = min(max(500 + b0 / G.RAD_PER_PULSE, G.P_LIM[0][0]), G.P_LIM[0][1])
        picker.send([j1] + list(BOOT[1:4]) + [n.pulses()[4]], None, 1.0)   # turntable toward it, the arm's home shape
        pts = [(G.AX + d * math.cos(b0), d * math.sin(b0)) for d in HELP_LOOK_D]
        for k, pt in enumerate(pts):
            t_cow = getattr(n, "cow_t", None)
            if n.aim((pt[0], pt[1], HELP_AIM_Z)):
                n.look()
                if getattr(n, "cow_t", None) != t_cow:
                    mark("HELP", "looking along the given direction (bearing %+.0f deg): cow seen in look %d (aimed %.1f m out)" % (
                        math.degrees(b0), k + 1, HELP_LOOK_D[k]))
                    target_o = n.cow_o
                    break
        else:
            mark("HELP", "looking along the given direction (bearing %+.0f deg): cow NOT seen at %s m%s" % (
                math.degrees(b0), ", ".join("%.1f" % d for d in HELP_LOOK_D),
                "" if getattr(n, "cow_o", None) is None else " - its last camera position is used"))
            if getattr(n, "cow_o", None) is not None:
                target_o = n.cow_o
    elif getattr(n, "cow_o", None) is not None:               # v10 r8: the cow, where the camera last saw it
        target_o, src = n.cow_o, "the cow, last seen by the camera"
    elif target_o is None:                                    # v10 r8: never seen: look around for it
        mark("HELP", "the cow has not been seen yet: sweeping the camera round in still looks")
        target_o, src = cow_sweep(n, picker, mark), "the cow, found by the sweep"
    if target_o is None:
        mark("HELP", "arm home. No rescue target location (cow not seen, no --target): nothing to look at")
        return
    t_R = P.to_robot(n, target_o)
    bearing, dist = math.degrees(math.atan2(t_R[1], t_R[0] - G.AX)), math.hypot(t_R[0], t_R[1])
    lim = math.degrees((G.P_LIM[0][1] - 500) * G.RAD_PER_PULSE)
    if not n.aim((t_R[0], t_R[1], HELP_AIM_Z)):               # no gaze pose: the look pose, turned toward the target
        j1 = min(max(500 + math.radians(bearing) / G.RAD_PER_PULSE, G.P_LIM[0][0]), G.P_LIM[0][1])
        picker.send([j1] + list(G.LOOK[1:]), None, 1.5)
    t_cow, o_before = getattr(n, "cow_t", None), getattr(n, "cow_o", None)
    r = n.look()
    seen_cow = getattr(n, "cow_t", None) != t_cow
    o_now = getattr(n, "cow_o", None)
    rec(n, "help", raw=getattr(n, "_last_look_raw", None), pose=(n.pos[0], n.pos[1], n.yaw), color="cow",   # v11 r2
        cube_R=P.to_robot(n, o_now) if seen_cow else None, cube_o=o_now if seen_cow else None,
        note="HELP look: cow %s" % ("seen" if seen_cow else "NOT seen"))
    mark("HELP", "camera turned toward the rescue target (%s): bearing %+.0f deg, %.2f m away (odom %.2f, %+.2f)%s | still look: %s"
         " | cow in this look: %s | the base has not moved. Driving there is stage C (not built yet)" % (
             src, bearing, dist, target_o[0], target_o[1],
             "" if abs(bearing) <= lim else " - beyond the turntable's reach (%.0f deg): the camera points as far as it goes" % lim,
             "no frame" if not r else "%d block(s) in view" % len(r[1]),
             ("yes, at odom (%.2f, %+.2f)%s" % (o_now[0], o_now[1], "" if o_before is None else ", %.3f m from where it was before" % (
                 math.hypot(o_now[0] - o_before[0], o_now[1] - o_before[1])))) if seen_cow else "NO"))


RESCUE_STEP = 0.20     # m, v12 r1 (2): at most this far between two still looks on the way to the cow (choice)
RESCUE_MAX_IT = 60     # v12 r1: still looks on one leg of the route before it gives up
RESCUE_LANE_FIRST = (math.radians(15.0), 0.35)   # v12 r8 (2): the first side-lane look after the turn may move it this much (r14: 0.20 -> 0.35)
SIDE_LOOK_X = 0.45     # m, r14 (1): the side-lane looks after the turn aim this far ahead ...
PAIR_DEG = 15.0        # deg, r15 (2): lane lines taken from the lines of a rejected look: at most this far off the heading
SIDE_LOOK_L = 0.20     # m, r14 (1): ... at lateral 0, + and - this (provisional frame)
RESCUE_LANE_TOL = (math.radians(15.0), 0.08)   # v12 r1 (1): a side-lane look within this heading / centre of the frame = kept
RESCUE_SAME = 0.08     # m, v12 r1 (3): a detection this close to a remembered object is that object
RESCUE_CLEAR = 0.02    # m, v12 r2 (1): free floor kept between the body and any object on the rescue path (choice; r3: 0.03
                       # -> 0.02: the bar along the left line + a block on the right left 22.3 cm, body + 2 x 3 cm = 23.3)
RESCUE_SEEN = (0.30, 0.80)   # m ahead, v12 r2 (3): a remembered object here, in the field of view and not seen -> gone
RESCUE_LAT_STEP = 0.01 # m, v12 r2 (1): spacing of the lateral positions tried
COW_STOP_X = 0.21      # m ahead of base_link: the base stops here for the close look (r7; r6 stopped at 0.168 on a far estimate)
COW_TIP_H = 0.045      # m, r7: fingertips above the floor at the cow grab - the bracket (29 mm above the tips) clears its back (68 mm)
COW_PRE = 0.075        # m, r7: fingertips this far above the grab height before going down (above the head, 84 mm)
RESCUE_COW_WHITE = 0.03  # r9 (1): during the rescue the cow finder needs only this white share (real cow up close: 0.05-0.13)
RESCUE_COW_TOP = 0.060   # m, r9 (1): ... but a top at least this high (cow 69-84 mm; the tallest debris, the tube, 49 mm)
COW_MAP_R = 0.10       # m, r9 (2): a detection this close to the cow is the cow - never debris in the rescue map
COW_R = 0.065          # m, r9 (2): the cow on the floor (put down while carrying) as a circle in the rescue map
SWAP_MAX = 6           # r9 (3): objects cleared at most while the cow is down, before it is grabbed again
COW_CLOSE_WHITE = 0.03 # r8 (1) (r9: 0.05 -> 0.03): white share needed in the close look (cow_find: 0.15; real 2026-12-08 frame 040: 0.15 just missed)
COW_CLOSE_R = 0.12     # m, r8 (1): ... and it must be this close to where the cow is remembered
COW_SQUEEZE = 15       # pulses past the first touch (real robot), r7 (CJ: "it should squeeze it a little")
COW_CARRY_DQ5 = (0, 188, -188, 375, -375)   # r7: wrist offsets tried for the carry view (0 / +-45 / +-90 deg)
CARRY_NEAR = 0.15      # m, r7: depth closer than this (or none) while carrying = the cow in front of the camera
RESCUE_END_MAX = 1.5   # m, r7: without an end line seen the robot goes at most this far along the main lane after the turn
CARRY_SKIP_R = 0.12    # m, r7: a detection this close to the jaws (xy) while carrying is the cow itself
PUSH_TRIES = 2         # v12 r1 (3): pushes of one object before it is picked up and put aside (CJ)
PUSH_BEYOND = 0.025    # m, v12 r1 (3): pushed this much past "just enough" (choice; r4: 0.015 -> 0.025)
PUSH_START = 0.025     # m, v12 r1 (3): fingertips start this far beside the object's side (choice)
PUSH_FRONT = 0.012     # m, v12 r2 (4): free floor between the bumper and the object to push (choice)
PUSH_TIP_H = 0.012     # m, v12 r1 (3): fingertips this high above the floor while pushing (at most 40 % of the object's height)
PUSH_N = 6             # v12 r1 (3): IK waypoints of the sweep
PUSH_DT = 0.35         # s per waypoint (choice)
PUSH_SEEN_R = 0.04     # m, r10 (3): after a push, a detection this close to the old -> new path is the pushed object
PUSH_AWAY_EXTRA = 0.10 # m, r10 (6): within half a lane width + this of the side lane's axis: pushed away from its opening
END_SAME = 0.10        # m, r10 (4): a line across this close (along) to the end line already seen is that line
END_AXIS = 0.05        # m, r10 (4): the end line must reach within this of the robot's axis (y = 0)
COW_GP_MAX = 320       # pulses, r11 (3): jaw servo stopped above this = closed past the cow's body (real grabs 256-259)
COW_GRAB_TRIES = 2     # r11 (3): grab attempts (each with its own close look)
WORLD_FAR = 0.15       # m, r13 (2): a reading this much farther than the object's best one does not move it
WORLD_MISSES = 2       # r13 (3): looks in a row with the object in view and not seen before it is removed
COL_SAT = 0.35         # r13 (2): saturation from which a colour reading counts as coloured
COL_HUE_DIFF = 30.0    # deg, r13 (2): two coloured readings further apart in hue are different objects (real: red 358,
                       # yellow 46-51, green 161-162, blue ~200; the cow and the floor < 0.25 saturation)
COW_SIDE = 0.177       # m, r11 (4): cow put down this far beside the base centre (half width + COW_R + RESCUE_CLEAR + 5 mm)


def world(n):
    """v12 r13: the whole-arena object map (odometry), created on first use"""
    if getattr(n, "rescue_map", None) is None:
        n.rescue_map = []
    return n.rescue_map


def det_rgb(n, cubes):
    """v12 r13 (2): median colour (RGB) of a 7 x 7 patch at each detection's centre in the colour image of the last
    look (n._last_look_raw); None where unknown"""
    out = [None] * len(cubes)
    raw = getattr(n, "_last_look_raw", None)
    if not cubes or raw is None or raw[3] is None or raw[4] is None or getattr(n, "cinfo", None) is None:
        return out
    try:
        rgb = img_to_np(raw[1])
        K = np.array(n.cinfo.k, float).reshape(3, 3)
        M = np.linalg.inv(raw[3]) @ np.linalg.inv(raw[4])    # base_link -> camera optical frame
        H, W = rgb.shape[:2]
        for i, c in enumerate(cubes):
            p = M @ np.array([c["pos"][0], c["pos"][1], c["pos"][2], 1.0])
            if p[2] < 0.05:
                continue
            u, v = int(K[0, 0] * p[0] / p[2] + K[0, 2]), int(K[1, 1] * p[1] / p[2] + K[1, 2])
            if 3 <= u < W - 3 and 3 <= v < H - 3:
                out[i] = tuple(float(x) for x in np.median(rgb[v - 3:v + 4, u - 3:u + 4].reshape(-1, 3), 0))
    except Exception:  # noqa: BLE001
        pass
    return out


def col_same(a, b):
    """v12 r13 (2): could two colour readings be one object? Different only if both are coloured and far apart in hue"""
    if a is None or b is None:
        return True
    import colorsys
    ha, sa, _ = colorsys.rgb_to_hsv(*[x / 255.0 for x in a])
    hb, sb, _ = colorsys.rgb_to_hsv(*[x / 255.0 for x in b])
    if sa < COL_SAT or sb < COL_SAT:
        return True
    d = abs(ha - hb) * 360.0
    return min(d, 360.0 - d) <= COL_HUE_DIFF


def world_add(n, o, c, col, rng):
    """v12 r13 (1)(2): one detection (dict as block_find's, odom position o, colour col, range rng) into the map.
    Returns (entry, new?)"""
    L = world(n)
    Lg, Wd = float(c.get("length") or 0.03), float(c.get("width") or 0.03)
    r = max(0.015, 0.5 * math.hypot(Lg, Wd))                 # a circle round the object: any rotation is covered
    hd = c.get("heading_out_deg")                             # r5 (1): the long side's direction (base_link, deg)
    yaw_o = None if (hd is None or c.get("edge")) else S.wrap(n.yaw + math.radians(hd))
    best = None
    for e in L:
        d = math.hypot(e["o"][0] - o[0], e["o"][1] - o[1])
        if d < RESCUE_SAME and col_same(e.get("col"), col) and (best is None or d < best[0]):
            best = (d, e)
    if best is not None:
        e = best[1]
        if rng <= e.get("seen_d", 9.9) + WORLD_FAR:          # (2): not a much farther reading than the best one
            if not c.get("edge"):                             # r5 (1): a whole view: position, size and direction
                e.update(o=(float(o[0]), float(o[1])), r=r, cz=float(c["pos"][2]), L=Lg, W=Wd, yaw_o=yaw_o)
            elif e.get("yaw_o") is None:                      # cut off: the centre seen is not the object's centre;
                e.update(r=max(e["r"], r))                    # only a circle-only object grows
            e["seen_d"] = min(e.get("seen_d", 9.9), rng) if c.get("edge") else rng
            if col is not None:
                e["col"] = col
        e["miss"] = 0
        return e, False
    e = dict(o=(float(o[0]), float(o[1])), r=r, cz=float(c["pos"][2]), why="block %.0f x %.0f mm" % (1000 * Lg, 1000 * Wd),
             pushes=0, L=Lg, W=Wd, yaw_o=yaw_o, col=col, seen_d=rng, miss=0)
    L.append(e)
    return e, True


def world_put(n, o, size, why, col=None, pushes=0):
    """v12 r13 (1): an object the robot put down (a pile, the HELP drop, a pick-aside) into the map"""
    e = dict(o=(float(o[0]), float(o[1])), r=max(0.015, 0.71 * size), cz=-BASE_UP + 0.015, why=why, pushes=pushes,
             col=col, seen_d=0.20, miss=0)
    world(n).append(e)
    return e


def world_pick(n):
    """v12 r13 (1): the clearing picked the block at n.last_pick_o: its entry leaves the map (returned)"""
    po = getattr(n, "last_pick_o", None)
    L = world(n)
    if po is None or not L:
        return None
    e = min(L, key=lambda q: math.hypot(q["o"][0] - po[0], q["o"][1] - po[1]))
    if math.hypot(e["o"][0] - po[0], e["o"][1] - po[1]) < RESCUE_SAME:
        L.remove(e)
        return e
    return None


def rescue_map_update(n, cubes, mark, skip_R=None, quiet=False):
    """v12 r2 (3) / r13: the detections of a still look (base_link, robot pose now) into the WHOLE-ARENA map (any lane
    or none), then the misses: an object in view, not hidden behind a nearer detection and not seen -> one miss,
    WORLD_MISSES in a row -> removed (never while carrying: the cow covers the view)."""
    if n.pos is None:
        return
    L = world(n)
    cols = det_rgb(n, cubes)
    seen, dets = [], []
    cw = getattr(n, "cow_o", None)
    for c, col in zip(cubes, cols):
        if skip_R is not None and math.hypot(c["pos"][0] - skip_R[0], c["pos"][1] - skip_R[1]) < CARRY_SKIP_R:
            continue                                          # r7: the cow in the jaws
        o = P.to_odom(n, c["pos"][:2])
        if cw is not None and math.hypot(o[0] - cw[0], o[1] - cw[1]) < COW_MAP_R:
            continue                                          # r9 (2): the cow (or a piece of it) is never debris
        if on_obstacle(n, o) is not None:
            continue
        dets.append((float(c["pos"][0]), float(c["pos"][1])))
        e, new = world_add(n, o, c, col, math.hypot(c["pos"][0], c["pos"][1]))
        seen.append(e)
        if new and not quiet and n.lane_o is not None:
            a, l = lane_coords(n, *o)
            mark("RESCUE", "object seen: %s at %.2f m along, %+.2f m across (%.2f m ahead of base_link, %s)" % (
                e["why"], a, l, c["pos"][0], "in the lane" if abs(l) - e["r"] < n.lane_o[3] / 2 else "outside the lane"))
    if cw is not None:                                        # r9 (2): an earlier "block" where the cow is now: gone
        L[:] = [e for e in L if math.hypot(e["o"][0] - cw[0], e["o"][1] - cw[1]) >= COW_MAP_R]
    fov = mem_half_fov(n)
    if skip_R is not None or fov is None:                     # (3): no misses while carrying
        return
    for e in list(L):
        if any(e is q for q in seen):
            continue
        R = P.to_robot(n, e["o"])
        rng, ang = math.hypot(R[0], R[1]), math.atan2(R[1], R[0])
        if not (RESCUE_SEEN[0] < R[0] < RESCUE_SEEN[1] and abs(ang) < MEM_FOV_K * fov):
            continue
        if any(math.hypot(*d) < rng - 0.01 and abs(math.atan2(d[1], d[0]) - ang) < math.atan2(MEM_HIDE, math.hypot(*d))
               for d in dets):
            continue                                          # behind a nearer object
        e["miss"] = e.get("miss", 0) + 1
        if e["miss"] >= WORLD_MISSES:
            L.remove(e)
            if not quiet:
                mark("RESCUE", "%s not seen where it was (%.2f m ahead, in view) %d looks in a row: removed from the map" % (
                    e["why"], R[0], WORLD_MISSES))


def world_png(n, note):
    """v12 r13 (5): top-down picture of the map around the robot (2.7 x 2.7 m) into the run folder"""
    Rc = getattr(n, "rec", None)
    if Rc is None or n.pos is None:
        return
    try:
        from PIL import Image as PI, ImageDraw as PD
        S_, px = 640, 240.0
        cx, cy = float(n.pos[0]), float(n.pos[1])

        def uv(x, y):
            return (S_ / 2 + (x - cx) * px, S_ / 2 - (y - cy) * px)
        im = PI.new("RGB", (S_, S_), (245, 245, 245))
        d = PD.Draw(im)
        for k in range(-4, 5):                                # 0.5 m grid
            d.line([uv(cx + 0.5 * k, cy - 2), uv(cx + 0.5 * k, cy + 2)], fill=(225, 225, 225))
            d.line([uv(cx - 2, cy + 0.5 * k), uv(cx + 2, cy + 0.5 * k)], fill=(225, 225, 225))
        for f, colr in ((getattr(n, "lane_o", None), (210, 170, 0)), (getattr(n, "main_frame", None), (150, 120, 0))):
            if f is None:
                continue
            c_, s2 = math.cos(f[2]), math.sin(f[2])
            ar = c_ * (cx - f[0]) + s2 * (cy - f[1])
            for lat in (-f[3] / 2, f[3] / 2):
                p = [(f[0] + c_ * a - s2 * lat, f[1] + s2 * a + c_ * lat) for a in (ar - 2.5, ar + 2.5)]
                d.line([uv(*p[0]), uv(*p[1])], fill=colr, width=3)
        for i, e in enumerate(world(n)):
            col = tuple(int(v) for v in e["col"]) if e.get("col") else (150, 150, 150)
            if e.get("yaw_o") is not None and e.get("L"):
                c_, s2 = math.cos(e["yaw_o"]), math.sin(e["yaw_o"])
                pts = [uv(e["o"][0] + c_ * a - s2 * b, e["o"][1] + s2 * a + c_ * b)
                       for a, b in ((e["L"] / 2, e["W"] / 2), (-e["L"] / 2, e["W"] / 2), (-e["L"] / 2, -e["W"] / 2), (e["L"] / 2, -e["W"] / 2))]
                d.polygon(pts, fill=col, outline=(0, 0, 0))
            else:
                q = uv(*e["o"])
                rr = e["r"] * px
                d.ellipse([q[0] - rr, q[1] - rr, q[0] + rr, q[1] + rr], fill=col, outline=(0, 0, 0))
            q = uv(*e["o"])
            d.text((q[0] + 6, q[1] - 6), "%d%s" % (i + 1, "p%d" % e["pushes"] if e.get("pushes") else ""), fill=(0, 0, 0))
        cw = getattr(n, "cow_o", None)
        if cw is not None:
            q = uv(*cw)
            d.ellipse([q[0] - 9, q[1] - 9, q[0] + 9, q[1] + 9], fill=(255, 255, 255), outline=(140, 60, 160), width=3)
            d.text((q[0] + 10, q[1] + 2), "cow", fill=(140, 60, 160))
        eo = getattr(n, "end_o", None)
        if eo is not None:
            q = uv(*eo)
            d.line([q[0] - 8, q[1] - 8, q[0] + 8, q[1] + 8], fill=(220, 0, 0), width=3)
            d.line([q[0] - 8, q[1] + 8, q[0] + 8, q[1] - 8], fill=(220, 0, 0), width=3)
        c_, s2 = math.cos(n.yaw), math.sin(n.yaw)
        body = [uv(cx + c_ * a - s2 * b, cy + s2 * a + c_ * b)
                for a, b in ((P.FRONT, HALF_W), (-BODY_BACK, HALF_W), (-BODY_BACK, -HALF_W), (P.FRONT, -HALF_W))]
        d.polygon(body, outline=(0, 90, 200))
        d.line([uv(cx, cy), uv(cx + 0.25 * c_, cy + 0.25 * s2)], fill=(0, 90, 200), width=3)
        d.text((6, 6), "%s | robot (%.2f, %+.2f) %.0f deg | %d object(s) | grid 0.5 m" % (
            note, cx, cy, math.degrees(n.yaw), len(world(n))), fill=(0, 0, 0))
        n.map_k = getattr(n, "map_k", 0) + 1
        im.save(os.path.join(Rc.folder, "map_%03d_k%03d.png" % (n.map_k, Rc.k)))
    except Exception:  # noqa: BLE001
        pass


def item_box(n, e):
    """v12 r10 (2): one rescue-map block as a box in lane coordinates (a_lo, a_hi, l_lo, l_hi, e)"""
    a, l = lane_coords(n, *e["o"])
    if e.get("yaw_o") is None:                                # direction unknown: a circle of half the diagonal
        ha = hl = e["r"]
    else:                                                     # r5 (1): its real extent along / across the lane
        ph = e["yaw_o"] - n.lane_o[2]
        ha = abs(0.5 * e["L"] * math.cos(ph)) + abs(0.5 * e["W"] * math.sin(ph))
        hl = abs(0.5 * e["L"] * math.sin(ph)) + abs(0.5 * e["W"] * math.cos(ph))
    return (a - ha, a + ha, l - hl, l + hl, e)


def rescue_items(n):
    """v12 r2 (1): every known object as a box in lane coordinates (a_lo, a_hi, l_lo, l_hi, ref): the rescue map's
    blocks and the bars (n.obstacles)"""
    out = [item_box(n, e) for e in n.rescue_map]
    for ob in getattr(n, "obstacles", []):
        (a1, l1), (a2, l2) = lane_coords(n, *ob["p1"]), lane_coords(n, *ob["p2"])
        out.append((min(a1, a2) - ob["r"], max(a1, a2) + ob["r"], min(l1, l2) - ob["r"], max(l1, l2) + ob["r"], ob))
    if getattr(n, "cow_down", False) and getattr(n, "cow_o", None) is not None:   # r9 (2): the cow on the floor: driven
        a, l = lane_coords(n, *n.cow_o)                                         # round, nothing pushed into it
        out.append((a - COW_R, a + COW_R, l - COW_R, l + COW_R, {"why": "the cow (put down)", "cow": True, "pushes": 99}))
    return out


def rescue_clear(items, ar, lr, a1, l1, skip=None, zero=None):
    """v12 r2 (1)(2): is the body's path free - first sideways at ar from lr to l1, then along from ar to a1 at l1 - of
    every object (+ RESCUE_CLEAR)? Objects under the body now are left out (they cannot be avoided by moving).
    r10 (1): no slide (l1 = lr) -> only the floor moved into is checked; `zero` (the object to push) without the margin.
    Returns the list of objects in the way (empty = free)."""
    def hit(it, a_lo, a_hi, l_lo, l_hi, m, m_lo=None, m_hi=None):
        m_lo, m_hi = m if m_lo is None else m_lo, m if m_hi is None else m_hi
        return it[0] - m < a_hi and it[1] + m > a_lo and it[2] - m_hi < l_hi and it[3] + m_lo > l_lo
    up = l1 >= lr                                             # r4: the margin only on the side the body slides toward
    slide = abs(l1 - lr) > 0.004                              # r10 (1)
    if a1 > ar + 1e-4:                                        # r6 (6): straight along: only the floor the bumper / rear MOVES INTO
        s_lo, s_hi = ar + P.FRONT, a1 + P.FRONT
    elif a1 < ar - 1e-4:
        s_lo, s_hi = a1 - BODY_BACK, ar - BODY_BACK
    else:
        s_lo = s_hi = None
    out = []
    for it in items:
        if it[4] is skip or hit(it, ar - BODY_BACK, ar + P.FRONT, lr - HALF_W, lr + HALF_W, 0.0):
            continue
        m = 0.0 if (zero is not None and it[4] is zero) else RESCUE_CLEAR   # r10 (1)
        if (slide and hit(it, ar - BODY_BACK, ar + P.FRONT, min(lr, l1) - HALF_W, max(lr, l1) + HALF_W, m,
                          0.0 if up else m, m if up else 0.0)) or \
                (s_lo is not None and it[0] - (m if a1 > ar else 0.0) < s_hi and
                 it[1] + (m if a1 < ar else 0.0) > s_lo and
                 it[2] - m < l1 + HALF_W and it[3] + m > l1 - HALF_W):
            out.append(it)
    return out


def rescue_lats(lim, prefer, cur=None):
    """v12 r2 (1): lateral positions in the lane band, nearest to `prefer` first. r10 (1): + `cur` (where the body is,
    also just outside the band after a re-centre) last, if no listed one is within 4 mm of it"""
    k = int(round(lim / RESCUE_LAT_STEP))
    ls = {round(i * RESCUE_LAT_STEP, 4) for i in range(-k, k + 1)} | {max(-lim, min(lim, prefer))}
    out = sorted(ls, key=lambda l: abs(l - prefer))
    if cur is not None and all(abs(cur - l) > 0.004 for l in out):
        out.append(round(cur, 4))
    return out


def rescue_move(n, ar, lr, a1, l1):
    """v12 r2 (1): sideways first (at ar), then straight along the lane - plain go-to-pose, no v10 detour (the path was
    checked against every object)"""
    yaw = n.lane_o[2]
    keep, n.obstacles = n.obstacles, []
    try:
        if abs(l1 - lr) > 0.004:
            drive_to5(n, *lane_to_odom(n, ar, l1), yaw, v_max=V_MAX * 0.6, timeout=15.0)
        if abs(a1 - ar) > 0.004:
            drive_to5(n, *lane_to_odom(n, a1, l1), yaw, v_max=V_MAX * 0.6, timeout=20.0)
    finally:
        n.obstacles = keep
    n.stop()


def rescue_lane_check(n, ref, mark):
    """v12 r1 (1): keep a look's lane only if it is the lane being followed (heading / centre within RESCUE_LANE_TOL).
    r8: right after the turn (n.lane_fresh) the first lane within RESCUE_LANE_FIRST re-centres the side lane."""
    if n.lane_o is None or ref is None:
        n.lane_o = ref
        return
    if n.lane_o is ref:
        return                                                # (this look saw no lane: nothing new)
    dyaw = abs(S.wrap(n.lane_o[2] - ref[2]))
    c, s_ = math.cos(ref[2]), math.sin(ref[2])
    dl = abs(-s_ * (n.lane_o[0] - ref[0]) + c * (n.lane_o[1] - ref[1]))
    tol = RESCUE_LANE_FIRST if getattr(n, "lane_fresh", False) else RESCUE_LANE_TOL
    if dyaw > tol[0] or dl > tol[1]:
        mark("RESCUE", "still look saw a lane %.0f deg / %.3f m off the one followed: ignored" % (math.degrees(dyaw), dl))
        n.lane_o = ref
    elif getattr(n, "lane_fresh", False):
        n.lane_fresh = False
        mark("RESCUE", "side lane seen: its centre is %.3f m from the frame used after the turn (%.0f deg): re-centred" % (
            dl, math.degrees(dyaw)))


def end_line_x(lane):
    """v12 r10 (4): x ahead (base_link) of the nearest line ACROSS the lane in the lane colour that reaches the robot's
    axis (y = 0, within END_AXIS) - lane_detect's target_x also counts purple lines, and the lavender cow in the jaws
    read as one (real run 165353, frame 065)"""
    xs = []
    for ln in lane.get("lines") or []:
        if ln.get("color") != LDM.LANE_COLOR or ln.get("kind") != "cross":
            continue
        th = math.radians(ln["angle_deg"])
        c, s_ = math.cos(th), math.sin(th)
        if abs(s_) < 0.2:
            continue
        px, py = ln["p"]
        s0 = (ln["from_to_x"][0] - px) / c if abs(c) > 0.05 else -0.5 * ln["len"]
        y0, y1 = py + s0 * s_, py + (s0 + ln["len"]) * s_
        if min(y0, y1) > END_AXIS or max(y0, y1) < -END_AXIS:
            continue
        x = px - py * c / s_
        if x > 0:
            xs.append(x)
    return min(xs) if xs else None


def push_found(n, r, o_a, o_b, rad):
    """v12 r10 (2)(3): the detection of look r within rad of the segment o_a -> o_b (odom), nearest to o_a (the cow
    is never it). Returns (distance to o_a, odom xy, detection) or None"""
    best = None
    cw = getattr(n, "cow_o", None)
    ex, ey = o_b[0] - o_a[0], o_b[1] - o_a[1]
    L2 = ex * ex + ey * ey
    for c in (r[1] if r else []):
        o = P.to_odom(n, c["pos"][:2])
        if cw is not None and math.hypot(o[0] - cw[0], o[1] - cw[1]) < COW_MAP_R:
            continue
        t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((o[0] - o_a[0]) * ex + (o[1] - o_a[1]) * ey) / L2))
        if math.hypot(o[0] - o_a[0] - t * ex, o[1] - o_a[1] - t * ey) < rad:
            da = math.hypot(o[0] - o_a[0], o[1] - o_a[1])
            if best is None or da < best[0]:
                best = (da, (float(o[0]), float(o[1])), c)
    return best


def in_main_lane(n, o, pad):
    """v12 r12 (3): while in the side lane (n.main_frame = the main lane's frame), is odom point o inside the main
    lane (+ pad)?"""
    mf = getattr(n, "main_frame", None)
    if mf is None:
        return False
    c, s_ = math.cos(mf[2]), math.sin(mf[2])
    return abs(-s_ * (o[0] - mf[0]) + c * (o[1] - mf[1])) < mf[3] / 2 + pad


def push_side(n, it, items, l_pass):
    """v12 r2 (4) / r3: which side and how far to push box `it` - just enough for the body at l_pass, never past the
    tape, no other object in the strip it slides through. r10 (6): near the side lane's opening (n.push_away) only away
    from it. Returns (d, sd, lt) or None"""
    ref = it[4]
    a_b, l_b = 0.5 * (it[0] + it[1]), 0.5 * (it[2] + it[3])
    r, r_a = 0.5 * (it[3] - it[2]), 0.5 * (it[1] - it[0])
    inner = n.lane_o[3] / 2 - TAPE_HALF
    others = [q for q in items if q[4] is not ref]
    s0 = 1.0 if l_b > l_pass else -1.0                        # r3: away from where the body will pass (l_pass) first
    sides = (s0, -s0)
    pa = getattr(n, "push_away", None)
    if pa is not None and abs(a_b - lane_coords(n, *pa[0])[0]) < n.lane_o[3] / 2 + PUSH_AWAY_EXTRA:
        sides = (-pa[1],)                                     # r10 (6)
    for sd in sides:                                          # +1 = to the left
        lt = l_pass + sd * (r + HALF_W + RESCUE_CLEAR + PUSH_BEYOND)   # just enough for the body at l_pass
        if sd * lt > inner - r - 0.005:                       # r3: never past the tape: as far as it may go instead
            lt = sd * (inner - r - 0.005)
        d = sd * (lt - l_b)
        if d < 0.005:
            continue                                          # r3: already clear on that side: not this push
        lo, hi = min(l_b, lt) - r, max(l_b, lt) + r           # the strip the object slides through
        if any(q[0] < a_b + r_a and q[1] > a_b - r_a and q[2] < hi and q[3] > lo for q in others):
            continue                                          # another object in that strip
        if in_main_lane(n, lane_to_odom(n, a_b, lt), r + 0.01):
            continue                                          # r12 (3): not into the main lane
        return (d, sd, lt)
    return None


def push_sweep(n, picker, it, items, side, base=None):
    """v12 r2 (4): base position (lane coords) and IK poses of the sweep. base None: a lateral position with a free path
    there (r10 (1): the pushed object itself in the check, without the margin); base (a, l): the base stays there.
    Returns (lb, a_p, h, l0, l1, poses) or None"""
    ref = it[4]
    d, sd, lt = side
    a_b, l_b = 0.5 * (it[0] + it[1]), 0.5 * (it[2] + it[3])
    r = 0.5 * (it[3] - it[2])
    ar, lr = lane_coords(n, *n.pos)
    h = max(0.006, min(PUSH_TIP_H, 0.4 * 2.0 * (ref.get("cz", G.CUBE_Z) + BASE_UP)))
    l0, l1 = l_b - sd * (r + PUSH_START), lt - sd * r         # fingertip laterals: beside it -> where its near side goes
    if base is None:
        a_p = min(a_b - GRASP_X, it[0] - PUSH_FRONT - P.FRONT)   # base along: the object GRASP_X ahead, bumper clear of it
        lats = rescue_lats(lane_limit(n), 0.5 * (l0 + l1), lr)
    else:
        a_p, lats = base[0], [base[1]]
    for lb in lats:
        if base is None and rescue_clear(items, ar, lr, a_p, lb, zero=ref):
            continue

        def tip(lat, z=0.0):                                  # arm-frame fingertip target with the base at (a_p, lb)
            return [(a_b - a_p) - G.AX, lat - lb, -BASE_UP + h + z + G.ZOFF]
        if ik_tip(picker, tip(l0), PK.PITCH, PK.PITCH_RANGE) is None or ik_tip(picker, tip(l1), PK.PITCH, PK.PITCH_RANGE) is None:
            continue                                          # the two ends first (fewer IK calls)
        pts = [tip(l0 + (l1 - l0) * k / (PUSH_N - 1)) for k in range(PUSH_N)]
        poses = [ik_tip(picker, p, PK.PITCH, PK.PITCH_RANGE) for p in [tip(l0, 0.05)] + pts + [tip(l1, 0.05)]]
        if all(p is not None for p in poses):
            return (lb, a_p, h, l0, l1, poses)
    return None


def rescue_push(n, picker, mark, it, items, l_pass):
    """v12 r2 (4)(5): push the object of box `it` sideways with the arm, just enough for the body to pass on the other
    side inside the lane. The base position is chosen BEFORE moving: free path there and IK for the whole sweep.
    r10 (2): a block is looked at up close from the push position first and the sweep planned from that.
    r10 (3): after the sweep the camera (wrist home, jaws out of view) checks the old -> new path. Returns True if a
    sweep was made (the map holds what the check saw), False if no push was possible."""
    ref = it[4]
    ar, lr = lane_coords(n, *n.pos)
    side = push_side(n, it, items, l_pass)
    ref["pushes"] = ref.get("pushes", 0) + 1                  # r4: every attempt counts as a try
    if side is None:
        mark("RESCUE", "PUSH not possible (try %d of %d): %s at %+.2f m across - no side of the lane leaves room (or another "
             "object is there, or only the side lane's opening)" % (ref["pushes"], PUSH_TRIES, ref["why"], 0.5 * (it[2] + it[3])))
        return False
    plan = push_sweep(n, picker, it, items, side)
    if plan is None:
        mark("RESCUE", "PUSH %s: no base position with a free path AND the arm reaching the whole sweep: not pushed" % ref["why"])
        return False
    d, sd, lt = side
    lb, a_p, h, l0, l1, poses = plan
    a_b, l_b = 0.5 * (it[0] + it[1]), 0.5 * (it[2] + it[3])
    mark("RESCUE", "PUSH %d of %d: %s %s by %.0f mm (%+.3f -> %+.3f m across; the body then passes at %+.3f m) | base to %.2f m "
         "along, %+.3f m across (%.2f m %s)" % (ref["pushes"], PUSH_TRIES, ref["why"], "left" if sd > 0 else "right", 1000 * d,
                                                l_b, lt, l_pass, a_p, lb, abs(a_p - ar), "back" if a_p < ar else "ahead"))
    rescue_move(n, ar, lr, a_p, lb)
    lane_ref = n.lane_o
    if "o" not in ref:                                        # r15 (1): a bar: close look first - not there = forgotten
        c_o = (0.5 * (ref["p1"][0] + ref["p2"][0]), 0.5 * (ref["p1"][1] + ref["p2"][1]))
        R = P.to_robot(n, c_o)
        r1 = n.look() if aim_direct(n, picker, (R[0], R[1], -BASE_UP + 0.01), q5=BOOT[4]) else None
        rescue_lane_check(n, lane_ref, mark)
        rec(n, "push_look", raw=getattr(n, "_last_look_raw", None) if r1 else None, pose=(n.pos[0], n.pos[1], n.yaw),
            cube_o=c_o, note="before push %d of %s (bar)" % (ref["pushes"], ref["why"]))
        if r1 is not None and not any(_seg_dist(P.to_odom(n, c["pos"][:2]), ref) < 0.05 for c in r1[1]):
            if ref in n.obstacles:
                n.obstacles.remove(ref)
            mark("RESCUE", "close look before the sweep: bar %s NOT there (nothing within 50 mm of it - a tape or a depth "
                 "artefact?): forgotten, no sweep" % ref["why"])
            return False
    if "o" in ref:                                            # r10 (2): a block: close look, then the sweep from what it shows
        o_exp = ref["o"]
        R = P.to_robot(n, o_exp)
        r1 = n.look() if aim_direct(n, picker, (R[0], R[1], ref.get("cz", G.CUBE_Z)), q5=BOOT[4]) else None
        rescue_lane_check(n, lane_ref, mark)
        rec(n, "push_look", raw=getattr(n, "_last_look_raw", None) if r1 else None, pose=(n.pos[0], n.pos[1], n.yaw),
            cube_o=o_exp, note="before push %d of %s" % (ref["pushes"], ref["why"]))
        f = push_found(n, r1, o_exp, o_exp, RESCUE_SAME)
        if f is None:
            mark("RESCUE", "close look before the sweep: %s NOT seen within %.0f mm of where it should be - no sweep (try %d of %d)" % (
                ref["why"], 1000 * RESCUE_SAME, ref["pushes"], PUSH_TRIES))
            return False
        c = f[2]
        upd = dict(o=f[1], cz=float(c["pos"][2]), seen_d=float(math.hypot(c["pos"][0], c["pos"][1])), miss=0)
        col = det_rgb(n, [c])[0]                              # r13 (2)
        if col is not None:
            upd["col"] = col
        if not c.get("edge"):                                 # a whole view: its size and direction too
            L, W = float(c.get("length") or 0.03), float(c.get("width") or 0.03)
            hd = c.get("heading_out_deg")
            upd.update(L=L, W=W, r=max(0.015, 0.5 * math.hypot(L, W)),
                       yaw_o=None if hd is None else S.wrap(n.yaw + math.radians(hd)))
        ref.update(upd)
        items = rescue_items(n)
        it = next(q for q in items if q[4] is ref)
        side = push_side(n, it, items, l_pass)
        ar2, lr2 = lane_coords(n, *n.pos)
        plan = push_sweep(n, picker, it, items, side, base=(ar2, lr2)) if side is not None else None
        moved = False
        if plan is None and side is not None:                 # the arm does not reach from here: one more base move
            plan = push_sweep(n, picker, it, items, side)
            moved = plan is not None
        mark("RESCUE", "close look: %s %.0f mm from the far estimate, %.0f x %.0f mm%s, at %+.3f m across%s" % (
            ref["why"], 1000 * f[0], 1000 * ref.get("L", 0), 1000 * ref.get("W", 0), " (cut off: size kept)" if c.get("edge") else "",
            0.5 * (it[2] + it[3]), " - base moved again" if moved else ""))
        if side is None or plan is None:
            mark("RESCUE", "after the close look: %s - no sweep" % (
                "no side leaves room (or it is already clear)" if side is None else "no base position / reach for the sweep"))
            return False
        if moved:
            rescue_move(n, ar2, lr2, plan[1], plan[0])
        d, sd, lt = side
        lb, a_p, h, l0, l1, poses = plan
        a_b, l_b = 0.5 * (it[0] + it[1]), 0.5 * (it[2] + it[3])
    q5 = 500 + RETRY_TURN                                     # jaws closed across the lane: a finger's side pushes
    picker.send(None, PK.GRIP_CLOSE, 0.5)
    for k, p in enumerate(poses):
        picker.send(list(p[:4]) + [q5], None, 1.0 if k < 2 else PUSH_DT)
    o_old = lane_to_odom(n, a_b, l_b)                         # r7 (CJ): no home pose - straight to the look below
    o_new = lane_to_odom(n, a_b, lt)
    lane_ref = n.lane_o
    mid = (0.5 * (o_old[0] + o_new[0]), 0.5 * (o_old[1] + o_new[1]))
    R = P.to_robot(n, mid)
    r2 = n.look() if aim_direct(n, picker, (R[0], R[1], ref.get("cz", G.CUBE_Z)), q5=BOOT[4]) else None   # r10 (3)
    rescue_lane_check(n, lane_ref, mark)
    rec(n, "push_check", raw=getattr(n, "_last_look_raw", None) if r2 else None, pose=(n.pos[0], n.pos[1], n.yaw),
        cube_o=o_new, note="after push %d of %s" % (ref["pushes"], ref["why"]))
    found = push_found(n, r2, o_old, o_new, PUSH_SEEN_R)
    o_now = found[1] if found is not None else o_old           # r10 (3): not seen = not assumed pushed
    if "o" in ref:                                            # a block of the map
        ref["o"] = (float(o_now[0]), float(o_now[1]))
        if found is not None:
            ref["cz"] = float(found[2]["pos"][2])
            ref["seen_d"], ref["miss"] = float(math.hypot(found[2]["pos"][0], found[2]["pos"][1])), 0   # r13
    else:                                                     # a bar: both ends move with it
        dx, dy = o_now[0] - o_old[0], o_now[1] - o_old[1]
        ref["p1"], ref["p2"] = (ref["p1"][0] + dx, ref["p1"][1] + dy), (ref["p2"][0] + dx, ref["p2"][1] + dy)
    if found is not None:
        got = sd * (lane_coords(n, *o_now)[1] - l_b)
        res = "object at %+.3f m across (planned %+.3f): moved %.0f of %.0f mm%s" % (
            lane_coords(n, *o_now)[1], lt, 1000 * got, 1000 * d, " - NOT pushed" if got < 0.3 * d else "")
    else:
        res = "object NOT seen on its old -> new path: kept at the old spot (not assumed pushed)"
    mark("RESCUE", "pushed (fingertips %.0f mm up, %.0f mm sweep); aimed look (wrist home): %s" % (1000 * h, 1000 * abs(l1 - l0), res))
    return True


def rescue_back_ok(n, mark, step=None):
    """v12 r11 (2): may track_pick back up BACKUP_STEP along the lane? Outside the rescue always; in it only if no
    object of the rescue map is behind (n.back_blocked records a refusal)"""
    if not getattr(n, "rescue_on", False) or n.lane_o is None:
        return True
    ar, lr = lane_coords(n, *n.pos)
    hits = rescue_clear(rescue_items(n), ar, lr, ar - (BACKUP_STEP if step is None else step), lr)
    if hits:
        n.back_blocked = True
        mark("APPROACH", "no back-up: %s is behind the robot (rescue map)" % hits[0][4].get("why", "an object"))
        return False
    return True


def rescue_lost(n, mark, ob):
    """v12 r10 (2) / r11 (2): the pick-aside did not find `ob`. Not seen although the robot could look -> off the map;
    not seen because a back-up was refused -> kept (the second time: False = stop the rescue)"""
    if ob not in n.rescue_map:
        return True
    if getattr(n, "back_blocked", False):
        ob["blocked"] = ob.get("blocked", 0) + 1
        if ob["blocked"] >= 2:
            mark("RESCUE", "%s cannot be reached without backing into another object (2 times): stopping" % ob["why"])
            return False
        mark("RESCUE", "%s not seen for the pick, but the back-up to see it was refused: kept in the map" % ob["why"])
        return True
    n.rescue_map.remove(ob)
    mark("RESCUE", "%s not found for the pick: removed from the map" % ob["why"])
    return True


def rescue_place_aside(n, picker, mark, ob):
    """v12 r6 (3): pick the object up (track_pick, as in the clearing) and put it down WITHOUT driving away: beyond the
    nearer-free lane line if the arm reaches (after a slide to that side of the lane band if needed), else inside the
    lane as far out as it goes. Returns True (placed) / "lost" / False (no IK at all: it stays in the jaws)."""
    n.back_blocked, n.last_pick_o = False, None
    ok, cz = track_pick(n, picker, "block", ob["o"], ob.get("cz", G.CUBE_Z), mark)
    if ok is None:
        return "lost"
    if not ok:
        return False
    n.wait(PK.T_LIFT + 0.1)
    po = getattr(n, "last_pick_o", None) or ob["o"]           # r11 (1): where the block in the jaws actually was
    near = min(n.rescue_map, key=lambda e: math.hypot(e["o"][0] - po[0], e["o"][1] - po[1]), default=None)
    if near is not None and math.hypot(near["o"][0] - po[0], near["o"][1] - po[1]) < RESCUE_SAME:
        if near is not ob:
            mark("RESCUE", "the block picked was %s (%.0f mm from where it was picked), not %s (%.0f mm away): that one "
                 "stays in the map" % (near["why"], 1000 * math.hypot(near["o"][0] - po[0], near["o"][1] - po[1]), ob["why"],
                                       1000 * math.hypot(ob["o"][0] - po[0], ob["o"][1] - po[1])))
        n.rescue_map.remove(near)
        ob = near
    else:
        mark("RESCUE", "the block picked is not in the rescue map (%s stays in it)" % ob["why"])
        ob = dict(ob, why="block picked near %s" % ob["why"])
    held = getattr(n, "held", None) or (0.04, 0.04, False)
    hr = 0.5 * max([v for v in held[:2] if v] or [0.04])
    tz = getattr(n, "grasp_tip_z", -BASE_UP + 0.01) + RELEASE_DROP
    half, inner = n.lane_o[3] / 2, n.lane_o[3] / 2 - TAPE_HALF
    q5 = n.pulses()[4]
    items = rescue_items(n)

    def room(sd):                                             # objects already lying near that line
        return sum(1 for it in items if sd * 0.5 * (it[2] + it[3]) > half - 0.08)

    def free(a, l):
        return all(not (it[0] - hr - 0.01 < a < it[1] + hr + 0.01 and it[2] - hr - 0.01 < l < it[3] + hr + 0.01) for it in items)

    def try_place(sd, lats, main_ok=False):
        ar, lr = lane_coords(n, *n.pos)
        for l in lats:
            for x in (0.05, 0.0, 0.10, -0.05):
                if not free(ar + x, l) or (not main_ok and in_main_lane(n, lane_to_odom(n, ar + x, l), hr + 0.01)):   # r12 (3)
                    continue
                R = P.to_robot(n, lane_to_odom(n, ar + x, l))
                tip = [R[0] - G.AX, R[1], tz + G.ZOFF]
                p_pre = ik_tip(picker, [tip[0], tip[1], tip[2] + PK.PRE_UP], PK.PITCH, PK.PITCH_RANGE)
                p_put = ik_tip(picker, tip, PK.PITCH, PK.PITCH_RANGE) if p_pre is not None else None
                if p_put is not None:
                    return (ar + x, l, tip, list(p_pre[:4]) + [q5], list(p_put[:4]) + [q5])
        return None
    plan = None
    for sd in sorted((1.0, -1.0), key=room):
        out_l = [sd * (half + d) for d in (0.06, 0.04, hr + 0.015)]
        plan = try_place(sd, out_l)
        if plan is None:                                      # slide toward that line (inside the band), then again
            ar, lr = lane_coords(n, *n.pos)
            lim = lane_limit(n)
            if not rescue_clear(rescue_items(n), ar, lr, ar, sd * lim):
                rescue_move(n, ar, lr, ar, sd * lim)
                plan = try_place(sd, out_l)
        if plan is not None:
            break
    if plan is None:                                          # inside the lane, as far out as it goes
        for sd in sorted((1.0, -1.0), key=room):
            plan = try_place(sd, [sd * (inner - hr - 0.005), sd * (inner - hr - 0.03)])
            if plan is not None:
                break
    if plan is None and getattr(n, "main_frame", None) is not None:   # r14 (3): last resort, a spot in the main lane
        for sd in sorted((1.0, -1.0), key=room):
            plan = try_place(sd, [sd * (half + dd) for dd in (0.06, 0.04, hr + 0.015)] +
                             [sd * (inner - hr - 0.005), sd * (inner - hr - 0.03)], main_ok=True)
            if plan is not None:
                mark("RESCUE", "place aside: no spot outside the main lane - put down in it (it stays in the map)")
                break
    if plan is None:
        mark("RESCUE", "place aside: no IK for any spot beside the robot - the object stays in the jaws")
        return False
    a, l, tip, p_pre, p_put = plan
    picker.send(p_pre, None, max(0.8, max(abs(x - y) for x, y in zip(p_pre, n.pulses())) / CARRY_SPEED))
    picker.send(p_put, None, T_PUT)
    picker.send(None, GRIP_OPEN, T_RELEASE)
    n.holding = False
    up = ik_tip(picker, [tip[0], tip[1], tip[2] + LIFT_CLEAR], PK.PITCH, PK.PITCH_RANGE)
    if up is not None:
        picker.send(list(up[:4]) + [q5], None, T_CLEAR)
    picker.send(BOOT, PK.GRIP_CLOSE, 1.2)
    o = lane_to_odom(n, a, l)
    if True:                                                  # r12 (1): always in the map (it may lie in another lane)
        n.rescue_map.append(dict(o=(float(o[0]), float(o[1])), r=max(0.015, 1.42 * hr), cz=cz, why=ob["why"], pushes=PUSH_TRIES,
                                 col=ob.get("col"), seen_d=0.20, miss=0))
    mark("RESCUE", "picked up and put down beside the robot, without driving away: %.2f m along, %+.3f m across (%s)" % (
        a, l, "beyond the lane line" if abs(l) - hr >= half else "inside the lane, as far out as the arm reaches"))
    return True


def aim_direct(n, picker, point_R, q5=None):
    """v12 r7 (CJ: no home pose in between): the camera at point_R in ONE move from wherever the arm is - gaze.py's
    search seeded with the home shape turned toward the point (its local search from an odd pose finds nothing)"""
    cur = n.pulses()
    j1 = min(max(500 + math.atan2(point_R[1], point_R[0] - G.AX) / G.RAD_PER_PULSE, G.P_LIM[0][0]), G.P_LIM[0][1])
    Pp = G.gaze_pose(list(point_R), [j1] + list(BOOT[1:4]) + [cur[4]])
    if Pp is None:
        return n.aim(point_R)
    Pp = list(Pp[:4]) + [cur[4] if q5 is None else q5]
    picker.send(Pp, None, 0.3 + max(abs(a - b) for a, b in zip(Pp[:4], cur[:4])) / AIM_SPEED)
    return True


def at_pose(n, Pp, tol=6.0):
    """v12 r7: servos 1-4 within tol pulses of Pp (no move needed)"""
    return max(abs(a - b) for a, b in zip(n.pulses()[:4], Pp[:4])) <= tol


def cow_close_look(n, picker, mark):
    """v12 r7: camera aimed at the remembered cow, one still frame, find_cow -> the cow (base_link 'pos', 'heading_deg' =
    its long side) or None; n.cow_o is updated by see_cow"""
    R = P.to_robot(n, n.cow_o)
    if not aim_direct(n, picker, (R[0], R[1], -BASE_UP + 0.04)):
        return None
    f = n.frame()
    if f is None:
        return None
    o_prev = n.cow_o
    keep, CFM.WHITE_MIN = CFM.WHITE_MIN, COW_CLOSE_WHITE     # r8 (1): up close the cow reads much less white
    try:
        cow = see_cow(n, f[0], f[1], "close look", 1.0)
    finally:
        CFM.WHITE_MIN = keep
    if cow is not None and math.hypot(n.cow_o[0] - o_prev[0], n.cow_o[1] - o_prev[1]) > COW_CLOSE_R:
        mark("RESCUE", "close look: the object found is %.2f m from the remembered cow - not taken" % (
            math.hypot(n.cow_o[0] - o_prev[0], n.cow_o[1] - o_prev[1])))
        n.cow_o, cow = o_prev, None
    tp = cam_pose(n, f[1])
    rec(n, "cow_look", raw=(f[2], f[0], f[1], tp[0] if tp else None, tp[1] if tp else None), pose=n.pose_at(f[2]),
        color="cow", cube_R=None if cow is None else cow["pos"][:2], note="close look at the cow")
    return cow


def carry_view(n, picker, mark, q5_grab):
    """v12 r7 (CJ: "the cow will get in the way of the camera ... rotate its wrist accordingly"): the home shape with the
    cow in the jaws, the wrist at COW_CARRY_DQ5 offsets; the one where the least of the image is the cow (depth closer
    than CARRY_NEAR, or none) is kept as n.carry_pose"""
    res, seen = [], set()
    for dq in COW_CARRY_DQ5:
        q5 = next((b + dq for b in (q5_grab, q5_grab - 750, q5_grab + 750) if 0 <= b + dq <= 1000), None)
        if q5 is None or round(q5) in seen:                   # r9 (4): past 0 / 1000 -> from the other end (180 deg
            continue                                          # grips the same way, the cow flipped)
        seen.add(round(q5))
        Pp = list(BOOT[:4]) + [q5]
        picker.send(Pp, None, max(0.5, max(abs(a - b) for a, b in zip(Pp, n.pulses())) / CARRY_SPEED))
        time.sleep(0.3)
        f = n.frame()
        if f is None:
            continue
        z = depth_m(img_to_np(f[1]), f[1].encoding)
        occ = float(np.mean(~(np.nan_to_num(z, nan=0.0) > CARRY_NEAR)))
        tp = cam_pose(n, f[1])
        rec(n, "carry_view", raw=(f[2], f[0], f[1], tp[0] if tp else None, tp[1] if tp else None), pose=n.pose_at(f[2]),
            color="cow", note="wrist %d (%+.0f deg from the grip): %.0f %% covered / no depth" % (q5, 0.24 * dq, 100 * occ))
        res.append((occ, dq, Pp))
    if not res:
        n.carry_pose = list(BOOT[:4]) + [q5_grab]
        return
    res.sort(key=lambda t: t[0])
    n.carry_pose = res[0][2]
    picker.send(n.carry_pose, None, max(0.5, max(abs(a - b) for a, b in zip(n.carry_pose, n.pulses())) / CARRY_SPEED))
    mark("RESCUE", "carry view: wrist offset %+d pulses kept - image covered by the cow (or no depth): %s" % (
        res[0][1], ", ".join("%+d: %.0f %%" % (t[1], 100 * t[0]) for t in sorted(res, key=lambda t: t[1]))))


def rescue_grab(n, picker, mark):
    """v12 r11 (3): up to COW_GRAB_TRIES grab attempts, each with its own close look. True = held."""
    for k in range(COW_GRAB_TRIES):
        if rescue_grab_once(n, picker, mark):
            return True
        if k + 1 < COW_GRAB_TRIES:
            mark("RESCUE", "cow grab attempt %d of %d failed: once more, with a new close look" % (k + 1, COW_GRAB_TRIES))
    return False


def rescue_grab_once(n, picker, mark):
    """v12 r7: STEP 3 - close look, base so the cow is GRASP_X ahead (centred as far as the lane band allows), jaws
    across its body (long side from the look), fingertips COW_TIP_H up, close (real robot: contact close, COW_SQUEEZE),
    lift, carry view. True = held."""
    n.stop()
    cow = cow_close_look(n, picker, mark)
    if cow is None:
        mark("RESCUE", "close look: the cow is NOT seen near (%.2f, %+.2f) odom - no grab" % tuple(n.cow_o))
        return False
    c, hd = cow["pos"], cow.get("heading_deg")
    mark("RESCUE", "close look: cow at (%.3f, %+.3f) from base_link, %.0f x %.0f mm, top %.0f mm, long side %s" % (
        c[0], c[1], 1000 * cow["length"], 1000 * cow["width"], 1000 * cow["height"],
        "?" if hd is None else "%+.0f deg" % hd))
    ar, lr = lane_coords(n, *n.pos)
    ac, lc = lane_coords(n, *n.cow_o)
    lim = lane_limit(n)
    rescue_move(n, ar, lr, ac - GRASP_X, max(-lim, min(lim, lc)))
    R = P.to_robot(n, n.cow_o)
    tip = [R[0] - G.AX, R[1], -BASE_UP + COW_TIP_H + G.ZOFF]
    p_pre = ik_tip(picker, [tip[0], tip[1], tip[2] + COW_PRE], PK.PITCH, PK.PITCH_RANGE)
    p_g = ik_tip(picker, tip, PK.PITCH, PK.PITCH_RANGE)
    if p_pre is None or p_g is None:
        mark("RESCUE", "cow grab: no IK (cow at (%.3f, %+.3f) from base_link)" % (R[0], R[1]))
        return False
    picker.send(list(p_pre[:4]) + [n.pulses()[4]], GRIP_OPEN, max(1.0, max(abs(a - b) for a, b in zip(p_pre[:4], n.pulses()[:4])) / AIM_SPEED))
    w = wrist_for_faces(n, hd, long_=True) if hd is not None else None
    q5 = w[0] if w is not None else 500
    picker.send(list(p_pre[:4]) + [q5], None, 0.6)
    picker.send(list(p_g[:4]) + [q5], None, PK.T_DOWN + 0.3)
    if REAL and getattr(n, "reader", None) is not None:
        global CONTACT_SQUEEZE
        keep, CONTACT_SQUEEZE = CONTACT_SQUEEZE, COW_SQUEEZE
        try:
            has, gp = close_to_contact(n, picker)[:2]
        finally:
            CONTACT_SQUEEZE = keep
        note = getattr(n, "grip_note", "")
        if has and gp is not None and gp > COW_GP_MAX:        # r11 (3): closed past the cow's body = nothing between
            has = False
            note += " | servo %d > %d: the jaws closed past where the cow's body would be" % (int(gp), COW_GP_MAX)
    else:
        picker.send(None, PK.GRIP_CLOSE, PK.T_CLOSE)
        has = holding(n)[0]
        note = getattr(n, "sim_grip_note", "")
    if has is False:
        picker.send(None, GRIP_OPEN, 0.5)
        picker.send(list(p_pre[:4]) + [q5], None, 0.6)
        mark("RESCUE", "cow grab: NOT held (%s) - jaws open, lifted" % note)
        return False
    n.holding = True
    picker.send(list(p_pre[:4]) + [q5], None, 0.8)
    mark("RESCUE", "cow GRABBED: fingertips %.0f mm up, wrist %s (servo 5 -> %d) | %s" % (
        1000 * COW_TIP_H, "across its body" if w is not None else "straight (no direction)", int(q5), note))
    carry_view(n, picker, mark, q5)
    if holding(n)[0] is False:
        mark("RESCUE", "cow lost from the jaws after the lift (%s)" % getattr(n, "sim_grip_note", ""))
        n.holding = False
        return False
    return True


def cow_put_down(n, picker, mark, spots_R, why):
    """v12 r7: put the held cow down at the first reachable base_link spot of spots_R (fingertips COW_TIP_H + RELEASE_DROP),
    open, lift. True = put down (n.cow_o = that spot)."""
    q5 = n.pulses()[4]
    for sp in spots_R:
        tip = [sp[0] - G.AX, sp[1], -BASE_UP + COW_TIP_H + RELEASE_DROP + G.ZOFF]
        p_pre = ik_tip(picker, [tip[0], tip[1], tip[2] + COW_PRE], PK.PITCH, PK.PITCH_RANGE)
        p_put = ik_tip(picker, tip, PK.PITCH, PK.PITCH_RANGE) if p_pre is not None else None
        if p_put is None:
            continue
        picker.send(list(p_pre[:4]) + [q5], None, max(0.8, max(abs(a - b) for a, b in zip(p_pre[:4], n.pulses()[:4])) / CARRY_SPEED))
        picker.send(list(p_put[:4]) + [q5], None, T_PUT + 0.3)
        picker.send(None, GRIP_OPEN, T_RELEASE)
        n.holding = False
        picker.send(list(p_pre[:4]) + [q5], None, T_CLEAR + 0.2)
        n.cow_o = tuple(float(v) for v in P.to_odom(n, sp))
        mark("RESCUE", "cow put down %s at (%.3f, %+.3f) from base_link" % (why, sp[0], sp[1]))
        return True
    mark("RESCUE", "cow put down %s: no IK for any spot - it stays in the jaws" % why)
    return False


def rescue_swap(n, picker, mark, it, items, l_pass, a1):
    """v12 r7 (CJ: "place the cow down carefully, push object to the side ... pick up cow again"): blocked while carrying
    -> the cow down beside the robot (side with fewer objects, inside the lane), the blocker pushed (or, after
    PUSH_TRIES, picked and put aside), the cow grabbed again. True = carrying again."""
    ob = it[4]
    half, inner = n.lane_o[3] / 2, n.lane_o[3] / 2 - TAPE_HALF
    room = {sd: sum(1 for q in items if sd * 0.5 * (q[2] + q[3]) > half - 0.10) for sd in (1.0, -1.0)}
    sd0 = min((1.0, -1.0), key=lambda v: room[v])            # the side with fewer objects
    ar, lr = lane_coords(n, *n.pos)
    lt = -sd0 * lane_limit(n)                                 # r11 (4): the base to the other side of the band first
    if abs(lt - lr) > 0.004 and not rescue_clear(items, ar, lr, ar, lt):
        rescue_move(n, ar, lr, ar, lt)
        ar, lr = lane_coords(n, *n.pos)
    spots = []
    for sd in (sd0, -sd0):
        l = max(-(inner - 0.03), min(inner - 0.03, lr + sd * COW_SIDE))
        for x in (0.05, 0.0, 0.10):
            spots.append(tuple(P.to_robot(n, lane_to_odom(n, ar + x, l))))
    mark("RESCUE", "%s blocks the way while carrying the cow: cow down beside the robot, clear the way, cow up again" % ob["why"])
    if not cow_put_down(n, picker, mark, spots, "beside the robot"):
        return False
    n.cow_down = True
    ref = n.lane_o
    for k in range(SWAP_MAX):                                 # r9 (3) (CJ: "if it has to move two, move two"): every
        picker.send(None, PK.GRIP_CLOSE, 0.5)                 # object blocking the stretch, THEN the cow again
        if ob.get("pushes", 0) >= PUSH_TRIES and "o" not in ob:   # r15 (1): a bar is never pushed more often
            mark("RESCUE", "bar %s still in the way after %d pushes and it cannot be picked: stopping (the cow is on the "
                 "floor)" % (ob["why"], ob["pushes"]))
            return False
        if ob.get("pushes", 0) >= PUSH_TRIES and "o" in ob:
            picker.send(None, GRIP_OPEN, 0.5)
            res = rescue_place_aside(n, picker, mark, ob)
            if res is False:
                return False
            if res == "lost" and not rescue_lost(n, mark, ob):   # r10 (2) / r11 (2)
                return False
        elif not rescue_push(n, picker, mark, it, items, l_pass) and ob.get("pushes", 0) >= PUSH_TRIES and "o" not in ob:
            return False
        picker.send(BOOT, PK.GRIP_CLOSE, 1.2)                 # a fresh look at the stretch (the cow is not in the jaws)
        r = n.look()
        if r is not None and n.lane_o is ref:
            lane_from_pair(n, r[0])                           # r15 (2)
        rescue_lane_check(n, ref, mark)
        ref = n.lane_o
        if r is not None:
            rescue_map_update(n, r[1], mark)
        items = rescue_items(n)
        free_items = [q for q in items if not q[4].get("cow")]   # (the cow will be in the jaws again)
        ar, lr = lane_coords(n, *n.pos)
        lim = lane_limit(n)
        cands = []
        for l in rescue_lats(lim, 0.0, lr):
            hits = rescue_clear(free_items, ar, lr, a1, l)
            cands.append((len(hits), abs(l), l, hits))
        nh, _, l_pass, hits = min(cands, key=lambda c: (c[0], c[1]))
        if nh == 0:
            mark("RESCUE", "the way is clear (%d object(s) moved while the cow was down): grabbing the cow again" % (k + 1))
            break
        fwd = [q for q in hits if (0.5 * (q[0] + q[1]) - ar) * (a1 - ar) > 0]   # r10 (1)
        it = min(fwd or hits, key=lambda q: abs(0.5 * (q[0] + q[1]) - ar))
        ob = it[4]
        mark("RESCUE", "still blocked while the cow is down: %s next (%.2f m ahead, %+.3f m across)" % (
            ob["why"], 0.5 * (it[0] + it[1]) - ar, 0.5 * (it[2] + it[3])))
    else:
        mark("RESCUE", "still blocked after %d objects moved: grabbing the cow again anyway" % SWAP_MAX)
    picker.send(None, GRIP_OPEN, 0.5)
    ok = rescue_grab(n, picker, mark)
    n.cow_down = not ok
    return ok


def rescue_leg(n, picker, mark, goal_fn, what, carry=False, end=False):
    """v12 r2 (1)(2): along the current lane to goal_fn() (odom) in a corridor: a still look before every step, the body's
    path checked against EVERY known object; a sideways position that clears them all -> slide, then forward; none ->
    the nearest object ahead is pushed with the arm (PUSH_TRIES), then picked up and put aside (a bar: pushed only)."""
    ref = n.lane_o
    for k_it in range(RESCUE_MAX_IT):
        lp = getattr(n, "carry_pose", BOOT) if carry else BOOT
        if not at_pose(n, lp):                                # r7: only when the arm is not there already
            picker.send(lp, None if carry else PK.GRIP_CLOSE, 1.2 if not carry else
                        max(0.6, max(abs(a - b) for a, b in zip(lp[:4], n.pulses()[:4])) / CARRY_SPEED))   # r3: jaws CLOSED
        if carry and holding(n)[0] is False:                  # r7 (sim): the cow fell out on the way
            mark("RESCUE", "the cow is NOT in the jaws any more (%s): grabbing it again" % getattr(n, "sim_grip_note", ""))
            n.holding = False
            if not rescue_grab(n, picker, mark):
                return False
        r = n.look()
        if r is not None and n.lane_o is ref:
            lane_from_pair(n, r[0])                           # r15 (2)
        rescue_lane_check(n, ref, mark)
        ref = n.lane_o
        if r is not None:
            rescue_map_update(n, r[1], mark, skip_R=G.tip_pos(n.pulses())[:2] if carry else None)
            world_png(n, "rescue: " + what)
            rec(n, "rescue", raw=getattr(n, "_last_look_raw", None), pose=(n.pos[0], n.pos[1], n.yaw), note=what)
            tx = end_line_x(r[0]) if end else None            # r7: the end line ahead; r10 (4): lane colour only
            if tx is not None:
                o_e = tuple(float(v) for v in P.to_odom(n, (tx, 0.0)))
                if getattr(n, "end_o", None) is None:
                    n.end_o = o_e
                    mark("RESCUE", "end line seen %.2f m ahead: on until the whole body is past it + 3 cm" % tx)
                elif abs(lane_coords(n, *o_e)[0] - lane_coords(n, *n.end_o)[0]) <= END_SAME:
                    n.end_o = o_e                             # the same line, seen nearer: refined
                else:
                    mark("RESCUE", "a line across %.2f m ahead is %+.2f m from the end line already seen: ignored" % (
                        tx, lane_coords(n, *o_e)[0] - lane_coords(n, *n.end_o)[0]))
        goal = goal_fn()
        ar, lr = lane_coords(n, *n.pos)
        ag, lg = lane_coords(n, *goal)
        lim = lane_limit(n)
        lg = max(-lim, min(lim, lg))
        items = rescue_items(n)
        if abs(ag - ar) < 0.02:                               # along the lane: there (r7: either way)
            if abs(lr - lg) > 0.01 and not rescue_clear(items, ar, lr, ar, lg):
                rescue_move(n, ar, lr, ar, lg)
            ar, lr = lane_coords(n, *n.pos)
            mark("RESCUE", "arrived %s (%.3f m along from the goal, %+.3f m across the lane)" % (what, ag - ar, lr))
            return True
        a1 = ag if abs(ag - ar) <= RESCUE_STEP else ar + math.copysign(RESCUE_STEP, ag - ar)   # r7: also backwards
        lats = rescue_lats(lim, lg, lr)                       # r10 (1): staying where the body is counts too
        go = next((l for l in lats if not rescue_clear(items, ar, lr, a1, l)), None)
        if go is not None:
            end_s = "" if not end else " | end line %s" % (
                "%.2f m ahead of base_link" % (lane_coords(n, *n.end_o)[0] - ar) if getattr(n, "end_o", None) is not None
                else "not seen yet")
            mark("RESCUE", "%s%.2f m along (path clear of %d known object(s))%s" % (   # r10 (5): every step
                "sideways to %+.3f m across, then " % go if abs(go - lr) > 0.004 else "straight on at %+.3f m across: " % lr,
                a1 - ar, len(items), end_s))
            rescue_move(n, ar, lr, a1, go)
            continue
        cands = []                                            # r3: the lateral position with the FEWEST objects in the way
        for l in lats:
            hits = rescue_clear(items, ar, lr, a1, l)
            cands.append((len(hits), abs(l - lg), l, hits))
        _, _, l_pass, hits = min(cands, key=lambda c: (c[0], c[1]))
        hits = [q for q in hits if not q[4].get("cow")]       # r9 (2): the cow is never pushed
        if not hits:
            mark("RESCUE", "only the cow (on the floor) is in the way %s: stopping" % what)
            return False
        fwd = [q for q in hits if (0.5 * (q[0] + q[1]) - ar) * (a1 - ar) > 0]   # r10 (1): one on the side the robot goes
        it = min(fwd or hits, key=lambda q: abs(0.5 * (q[0] + q[1]) - ar))   # the nearest of them is pushed (away from l_pass)
        ob = it[4]
        if carry:                                             # r7: cow down, clear the way, cow up again
            if not rescue_swap(n, picker, mark, it, items, l_pass, a1):
                return False
            n.lane_o = ref
            continue
        if ob.get("pushes", 0) >= PUSH_TRIES:
            if "o" not in ob:
                mark("RESCUE", "bar %s still in the way after %d pushes and it cannot be picked: stopping" % (ob["why"], ob["pushes"]))
                return False
            mark("RESCUE", "%s still in the way after %d pushes: picked up and put aside on the spot" % (ob["why"], ob["pushes"]))
            picker.send(None, GRIP_OPEN, 0.5)                 # r3: open for the pick, closed again by the next look
            res = rescue_place_aside(n, picker, mark, ob)     # r6 (3): no carry to the lane edge
            if res is False:
                return False
            if res == "lost" and not rescue_lost(n, mark, ob):   # r10 (2) / r11 (2)
                return False
            n.lane_o = ref
            continue
        mark("RESCUE", "%s blocks the way (%.2f m ahead, %+.3f m across): no lateral position clears the next %.2f m; at %+.3f m "
             "across only %d object(s) are in the way, the nearest is pushed" % (
                 ob["why"], 0.5 * (it[0] + it[1]) - ar, 0.5 * (it[2] + it[3]), a1 - ar, l_pass, len(hits)))
        if not rescue_push(n, picker, mark, it, items, l_pass) and ob.get("pushes", 0) >= PUSH_TRIES and "o" not in ob:
            return False
    mark("RESCUE", "gave up %s after %d still looks" % (what, RESCUE_MAX_IT))
    return False


def rescue_cow_finder():
    """v12 r9 (1): the cow finder for the rescue - a less white object counts if its top is cow-high"""
    CFM.WHITE_MIN = min(CFM.WHITE_MIN, RESCUE_COW_WHITE)
    CFM.H_COW = (max(CFM.H_COW[0], RESCUE_COW_TOP), CFM.H_COW[1])


def lane_from_pair(n, lane):
    """v12 r15 (2): when lane_detect rejected the look (real run 180945 frame 060: a tan floor patch read as a yellow line
    at 26 deg was paired with the left line -> 0.17 m), the nearest yellow lines ALONG the heading (|angle| <= PAIR_DEG)
    left and right whose distance is a plausible lane width (LANE_W_OK) give the lane: n.lane_o (robot pose now).
    True = set."""
    if lane is None or (lane.get("lane_ok") and lane.get("lane_width")):
        return False
    xr = SIDE_LOOK_X
    ys = []
    for ln in lane.get("lines") or []:
        if ln.get("color") != LDM.LANE_COLOR or abs(ln["angle_deg"]) > PAIR_DEG or ln.get("len", 0.0) < 0.08:
            continue
        ys.append((ln["p"][1] + (xr - ln["p"][0]) * math.tan(math.radians(ln["angle_deg"])), ln["angle_deg"]))
    left = sorted([y for y in ys if y[0] > 0], key=lambda y: y[0])
    right = sorted([y for y in ys if y[0] <= 0], key=lambda y: -y[0])
    for lf in left:
        for rt in right:
            head = 0.5 * (lf[1] + rt[1])
            w = (lf[0] - rt[0]) * math.cos(math.radians(head))
            if LDM.LANE_W_OK[0] <= w <= LDM.LANE_W_OK[1]:
                c = P.to_odom(n, (xr, 0.5 * (lf[0] + rt[0])))
                n.lane_o = (float(c[0]), float(c[1]), S.wrap(n.yaw + math.radians(head)), float(w))
                return True
    return False


def side_lane_find(n, picker, mark):
    """v12 r14 (1): right after the turn into the side lane (provisional frame, n.lane_fresh): still looks aimed
    SIDE_LOOK_X ahead at lateral 0, +SIDE_LOOK_L, -SIDE_LOOK_L; the first that sees both lines re-centres the frame
    (rescue_lane_check, RESCUE_LANE_FIRST), then the base slides sideways to the side lane's centre if the path is
    clear. True = the side lane was seen."""
    prov = n.lane_o
    for lat in (0.0, SIDE_LOOK_L, -SIDE_LOOK_L):
        R = P.to_robot(n, lane_to_odom(n, SIDE_LOOK_X, lat))
        r = n.look() if aim_direct(n, picker, (R[0], R[1], -BASE_UP), q5=BOOT[4]) else None
        rec(n, "side_find", raw=getattr(n, "_last_look_raw", None) if r else None, pose=(n.pos[0], n.pos[1], n.yaw),
            note="side lane look at %+.2f m" % lat)
        if r is not None:
            rescue_map_update(n, r[1], mark)
            if n.lane_o is prov and lane_from_pair(n, r[0]):  # r15 (2)
                mark("RESCUE", "side lane from the lines of a look lane_detect rejected (%s)" % "; ".join(r[0].get("flags", [])))
        rescue_lane_check(n, prov, mark)
        if not getattr(n, "lane_fresh", False):              # re-centred on the side lane
            ar, lr = lane_coords(n, *n.pos)
            lim = lane_limit(n)
            lt = max(-lim, min(lim, 0.0))
            if abs(lr - lt) > 0.01:
                if rescue_clear(rescue_items(n), ar, lr, ar, lt):
                    mark("RESCUE", "side lane found (look at %+.2f m): the robot is %+.3f m off its centre - the slide there "
                         "is blocked, the legs slide later" % (lat, lr))
                else:
                    mark("RESCUE", "side lane found (look at %+.2f m): sliding %+.3f m to its centre before driving in" % (
                        lat, lt - lr))
                    rescue_move(n, ar, lr, ar, lt)
            else:
                mark("RESCUE", "side lane found (look at %+.2f m): the robot is on its centre" % lat)
            return True
        n.lane_o = prov
    mark("RESCUE", "side lane NOT seen in %d looks after the turn: driving on in the frame of the turn" % 3)
    return False


def rescue_go(n, picker, mark):
    """v12 r1: STAGE C, drive to the cow (header, v12 r1): main lane -> turn 90 deg -> side lane -> cow GRASP_X ahead"""
    cow = getattr(n, "cow_o", None)
    if cow is None or n.lane_o is None:
        mark("RESCUE", "no cow position / no lane: no rescue drive")
        return False
    world(n)                                                  # r13: the whole-arena map, kept from the clearing
    n.rescue_placed = []
    rescue_cow_finder()                                       # r9 (1)
    n.rescue_on = True                                        # r5 (2): the HELP call is handled; a later one changes nothing
    ev = getattr(n, "help_evt", None)
    if ev is not None:
        ev.clear()
    hd = getattr(n, "help_drop", None)                        # r4: the block the HELP response just dropped (it may lie
    if hd is not None:                                        # where the camera does not see it): known from the start
        world_put(n, hd[0], 2.0 * hd[1], "block dropped at the HELP call")
        a_d, l_d = lane_coords(n, *hd[0])
        mark("RESCUE", "the block dropped at the HELP call is in the map: %.2f m along, %+.3f m across" % (a_d, l_d))
    a_c, l_c = lane_coords(n, *cow)
    sd = 1.0 if l_c > 0 else -1.0
    mark("RESCUE", "cow at %.2f m along the main lane, %+.2f m across: side lane on the %s; first along the main lane to %.2f m" % (
        a_c, l_c, "left" if sd > 0 else "right", a_c))
    n.push_away = (tuple(cow), sd)                            # r10 (6): near the side lane's axis, push away from its opening
    if not rescue_leg(n, picker, mark, lambda: lane_to_odom(n, lane_coords(n, *n.cow_o)[0], 0.0), "at the side lane's entrance"):
        return False
    main = n.lane_o
    j_o = (float(n.pos[0]), float(n.pos[1]))                  # r7: the junction (the way back)
    syaw = S.wrap(main[2] + sd * math.pi / 2)
    near = [e for e in n.rescue_map if math.hypot(*P.to_robot(n, e["o"])) < 0.20]
    if near:
        mark("RESCUE", "WARNING: %d known object(s) within 0.20 m of base_link while turning (the rear corners sweep 0.17 m)" % len(near))
    n.stop()
    drive_to5(n, n.pos[0], n.pos[1], syaw, v_max=V_MAX * 0.6, timeout=20.0)
    n.lane_o = (float(n.pos[0]), float(n.pos[1]), syaw, main[3])   # the side lane: provisional frame, looks refine it
    n.lane_fresh = True                                       # r8 (2): the first side-lane look may re-centre it
    n.push_away = None
    n.main_frame = main                                       # r12 (3)
    side_lane_find(n, picker, mark)                           # r14 (1)
    mark("RESCUE", "turned %+.0f deg in place into the side lane (heading now %.0f deg odom); %d known object(s) in the map" % (
        math.degrees(sd * math.pi / 2), math.degrees(n.yaw), len(n.rescue_map)))
    ok = rescue_leg(n, picker, mark, lambda: lane_to_odom(n, lane_coords(n, *n.cow_o)[0] - COW_STOP_X, 0.0), "at the cow")
    if not ok:
        return False
    t_R = P.to_robot(n, n.cow_o)
    mark("RESCUE", "at the cow: remembered at (%.3f, %+.3f) from base_link - close look, then the grab" % (t_R[0], t_R[1]))
    picker.send(None, GRIP_OPEN, 0.5)                         # r3: the jaws open at the cow (for the grab)
    if not rescue_grab(n, picker, mark):
        return False
    # r7: back out of the side lane (the camera keeps looking at where the robot came from: the map is used)
    if not rescue_leg(n, picker, mark, lambda: j_o, "back at the side lane's entrance", carry=True):
        return False
    n.stop()
    drive_to5(n, n.pos[0], n.pos[1], main[2], v_max=V_MAX * 0.6, timeout=20.0)
    n.lane_o = (float(n.pos[0]), float(n.pos[1]), main[2], main[3])
    n.main_frame = None
    n.push_away = (j_o, sd)                                   # r10 (6)
    mark("RESCUE", "turned %+.0f deg back toward the main lane's far end (heading %.0f deg odom), %d known object(s) in it" % (
        math.degrees(-sd * math.pi / 2), math.degrees(n.yaw), len(n.rescue_map)))
    n.end_o = None
    a_turn = lane_coords(n, *n.pos)[0]

    def end_goal():                                           # the whole body past the end line (CJ)
        ar_, lr_ = lane_coords(n, *n.pos)
        if getattr(n, "end_o", None) is None:                 # not seen yet: on, at most RESCUE_END_MAX past the turn
            return lane_to_odom(n, min(ar_ + 0.40, a_turn + RESCUE_END_MAX), 0.0)
        return lane_to_odom(n, lane_coords(n, *n.end_o)[0] + BODY_BACK + 0.03, 0.0)
    if not rescue_leg(n, picker, mark, end_goal, "past the end line", carry=True, end=True):
        return False
    if getattr(n, "end_o", None) is None:
        mark("RESCUE", "the end line was never seen - stopping here with the cow")
        return False
    cow_put_down(n, picker, mark, [(GRASP_X, 0.0), (GRASP_X + 0.03, 0.0), (GRASP_X - 0.02, 0.0)], "past the end line")
    picker.send(BOOT, None, 1.2)
    mark("RESCUE", "RESCUED: the cow is past the end line, the robot's whole body too")
    return True


def handle_cube(n, picker, color, cube_o, cz, placed_o, mark):
    """approach + pick + carry + place, base and arm together. Arm back to the boot pose while the mission goes on."""
    for ob in list(getattr(n, "obstacles", None) or []):    # v11 r3 (1): a bar near this object: measure it first
        if not ob.get("checked") and _seg_dist(cube_o, ob) < BAR_NEAR:
            bar_check(n, ob, cz, mark)
    mark("APPROACH", "%s cube: driving to it while the arm tracks it" % color)
    ok, cz = track_pick(n, picker, color, cube_o, cz, mark)
    if ok is None:                                            # v4: cube lost / not reachable -> back to LOOK
        n.stop()
        n.boot_pose()
        return "lost"
    if not ok:
        mark("ABORT", "no IK solution for the pick"); return False
    picked = world_pick(n)                                    # v12 r13 (1): the block in the jaws leaves the map
    ok, drop_o, drop_R = carry_place(n, picker, color, cz, placed_o, mark)
    if ok is None:                                            # v5 r3: the cube fell out on the way -> back to LOOK
        n.stop()
        n.boot_pose()
        return "lost"
    if not ok:
        mark("ABORT", "no IK solution for the place - cube still held"); return False
    placed_o.append((float(drop_o[0]), float(drop_o[1])))
    held = getattr(n, "held", None) or (0.04, 0.04, False)    # v12 r13 (1): the put-down block onto the map
    world_put(n, drop_o, max([v for v in held[:2] if v] or [0.04]), "block put down at the lane edge (clearing)",
              col=picked.get("col") if picked else None, pushes=PUSH_TRIES)
    mark("PLACE", "placed at (%.3f, %+.3f)" % (drop_R[0], drop_R[1]))
    if LOOK_AFTER_PLACE:
        n.boot_pose()                                         # v4: wait until the arm (camera) is home and still
    else:
        n.send_nb(BOOT, GRIP_OPEN, 1.0)                       # arm home WHILE the next look / cruise starts
    return True


def main():
    global GRIP_OPEN, CONTACT_SQUEEZE, J2_OFFSET, PLACE_SHIFT, DROP_OUT, SQUARE_TOL, WIDE_MM, SY_MEM   # (SY: --drop-out, --square-tol, --wide-mm) (r7: --squeeze, r13: --j2-offset, r14: --place-shift)
    ap = argparse.ArgumentParser(description="EC545 clear-the-lane mission (sim first)")
    ap.add_argument("--steps", action="store_true", help="old step-and-look FOLLOW instead of continuous CRUISE")
    ap.add_argument("--dry", action="store_true", help="one LOOK and the decision; nothing moves")
    ap.add_argument("--real", action="store_true", help="real robot (wall clock). Wheels move: only when CJ says so")
    ap.add_argument("--speed", type=float, default=1.0, help="scale every base speed (0.3-1.0), e.g. 0.5 for a first real run")
    ap.add_argument("--no-rec", action="store_true", help="v4: don't save snapshots (rec_v10_<time>/)")
    ap.add_argument("--cubes", type=int, default=None, help="v4: stop (DONE) after clearing this many cubes (0 = no limit). "
                    "Default 3; with --park the default is 0, so the run ends in the target box (v5 r4)")
    ap.add_argument("--park", action="store_true", help="v4: also look for the purple target and park (off by default)")
    ap.add_argument("--linecheck", action="store_true", help="v5 r4: still look at the lane line before the put-down (new, "
                    "not run on the robot yet; off = drop spot from the remembered lane as in v4)")
    ap.add_argument("--target-min", type=float, default=None, help="v5b: a line across the lane closer than this (m) to the "
                    "start position is the start line, not the target. Default 1.0 with LANE_COLOR=yellow, else 0 (off)")
    ap.add_argument("--grip", type=int, default=None, help="v5 r2, --real: gripper close pulse (default 410 since r4; allowed 380-420: "
                    "420 overshot and heated on 2026-11-16)")
    ap.add_argument("--place-shift", type=float, default=None, help="v10 r14: m the base slides further toward the line for "
                    "a put-down, with the drop spot moved out the same (default %.3f; 0 .. %.3f so the body stays in the lane)" % (
                        PLACE_SHIFT, LANE_MARGIN - 0.005))
    ap.add_argument("--drop-out", type=float, default=None, help="SY: m from the line centre to the drop spot before the PLACE_SHIFT slide (default %.3f; 0.030 .. 0.100)" % DROP_OUT)
    ap.add_argument("--no-memory", action="store_true", help="SY (TASK_231): no object memory / retry / camera-first "
                    "(sy2 behaviour: targets from the current frame only)")
    ap.add_argument("--square-tol", type=float, default=None, help="SY: m; a turned grip within this of the first width "
                    "is kept as a roughly square object (default %.3f; 0 .. 0.015)" % SQUARE_TOL)
    ap.add_argument("--wide-mm", type=float, default=None, help="SY: mm; a first touch wider than this = gripped along the "
                    "long side -> turn the wrist (default %.0f; 40 .. 54)" % WIDE_MM)
    ap.add_argument("--j2-offset", type=int, default=None, help="v10 r13, --real: pulses added to servo 2 at the grasp pose "
                    "(default %d; + = fingertips higher, about 0.5 mm per pulse; allowed -10..20)" % J2_OFFSET)
    ap.add_argument("--squeeze", type=float, default=None, help="v10 r7, --real: gripper pulses past the first touch for the "
                    "hold (default %.0f = about %.1f mm; allowed 10-%.0f: a fixed 420 heated the servo on 2026-11-16)" % (
                        CONTACT_SQUEEZE, CONTACT_SQUEEZE / CONTACT_PER_MM, SQUEEZE_MAX))
    ap.add_argument("--target", type=float, nargs=2, default=None, metavar=("X", "Y"), help="v9: rescue target for the HELP call, "
                    "m in odometry (from the start pose). Default in the sim: the rescue marker of --truth")
    ap.add_argument("--truth", default=os.path.join(HERE, "..", "isaacsim", "arena_truth_v2.json"), help="v9 (sim): arena file "
                    "written by build_arena_v2.py; the rescue target is read from it")
    ap.add_argument("--voice", action="store_true", help="v9 r4 (real robot): the word \"help\" heard by the voice box's "
                    "microphone is the HELP call (Vosk, offline; the keyboard still works)")
    ap.add_argument("--voice-model", default="/home/ubuntu/vosk_pi/vosk-model-small-en-us-0.15", help="v9 r4: Vosk model folder")
    a = ap.parse_args()
    global V_MAX, V_CRUISE, V_SLOW, V_TRACK, V_MEMORY, VY_MAX, WZ_MAX, PARK_SEE, REAL, LINE_CHECK, TARGET_MIN
    LINE_CHECK = bool(a.linecheck)
    TARGET_MIN = a.target_min if a.target_min is not None else (1.0 if LDM.LANE_COLOR == "yellow" else 0.0)
    print("v12 r18 (rescue: drive to the cow, grab, carry past the end line) on v11 (= SY's v10 sy3: object memory + one retry; v10: go around the bar) on v5b: lane lines %s | OPENBLAS_NUM_THREADS=%s | a line across the lane within %.1f m of the start is not the target%s" % (
        LDM.LANE_COLOR.upper(), os.environ.get("OPENBLAS_NUM_THREADS"), TARGET_MIN, "" if TARGET_MIN > 0 else " (off)"))
    cubes_auto = a.cubes is None and not a.park       # v7: no --cubes -> stop after the number the survey counts in the lane
    if a.cubes is None:                               # v5 r4: --park = clear every cube, then park in the target box
        a.cubes = 0 if a.park else 3
    if not a.park:
        PARK_SEE = -1.0                               # v4: target off - a purple line never triggers PARK
    k = max(0.3, min(1.0, a.speed))
    if k < 1.0:                                       # never below the motors' useful minimum V_MIN_TRACK
        V_MAX, V_CRUISE, V_TRACK, VY_MAX, WZ_MAX = V_MAX * k, V_CRUISE * k, V_TRACK * k, VY_MAX * k, WZ_MAX * k
        V_SLOW, V_MEMORY = max(V_MIN_TRACK, V_SLOW * k), max(V_MIN_TRACK, V_MEMORY * k)
        print("speed x%.2f: cruise %.2f, approach/carry %.2f, go-to %.2f m/s" % (k, V_CRUISE, V_TRACK, V_MAX))
    if a.real:
        print("--real: this drives the REAL wheels. Robot on the floor, clear lane, one person at the switch.")
        if input("type YES to continue: ").strip() != "YES":
            return
        S.USE_SIM_TIME = False
        REAL = True                                       # v5: speed floor in go-to moves
        GRIP_OPEN = PK.GRIP_OPEN = REAL_GRIP_OPEN         # real gripper values (team rule: gripper 200-700)
        PK.GRIP_CLOSE = REAL_GRIP_CLOSE
        if a.grip is not None:                            # v5 r2: try a firmer close without editing the file
            PK.GRIP_CLOSE = max(380, min(420, a.grip))
        print("real robot: gripper open %d / close %d" % (GRIP_OPEN, PK.GRIP_CLOSE))
        G.P_LIM[0] = (G.P_LIM[0][0], min(G.P_LIM[0][1], REAL_J1_MAX))   # v9 r5
        print("real robot: camera aims keep the turntable at or below pulse %d" % G.P_LIM[0][1])
        if a.j2_offset is not None:                       # v10 r13
            J2_OFFSET = max(-10, min(20, a.j2_offset))
        print("real robot: servo 2 %+d pulses at the grasp pose (sag compensation)" % J2_OFFSET)
        if a.squeeze is not None:                         # v10 r7: a firmer (or lighter) hold without editing the file
            CONTACT_SQUEEZE = max(10.0, min(SQUEEZE_MAX, a.squeeze))
        print("real robot: hold = first touch + %.0f pulses (about %.1f mm), never past %.0f" % (
            CONTACT_SQUEEZE, CONTACT_SQUEEZE / CONTACT_PER_MM, CONTACT_LIMIT))
    if SignalHandlerOptions is not None:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    else:
        rclpy.init()   # Ctrl+C -> KeyboardInterrupt, ROS stays up so
    n = Mission()                                                # the zero-speed stop below still gets out
    n.help_evt, n.help_busy, n.holding, n.help_t = threading.Event(), False, False, 0.0   # v9
    n.obstacles, n.survey_lane_o, n.goal_minus = [], [], 0      # v10
    BF.SIZE_MAX = max(BF.SIZE_MAX, OBST_SIZE_MAX)                # v10: a long bar must still be seen
    target_o, target_src = rescue_target_odom(a)
    if a.place_shift is not None:                                # v10 r14
        PLACE_SHIFT = max(0.0, min(LANE_MARGIN - 0.005, a.place_shift))
    if a.drop_out is not None:                                   # SY (TASK_225)
        DROP_OUT = max(0.030, min(0.100, a.drop_out))
    if a.square_tol is not None:                                 # SY (TASK_229 b)
        SQUARE_TOL = max(0.0, min(0.015, a.square_tol))
    if a.wide_mm is not None:                                    # SY (TASK_229 d)
        WIDE_MM = max(40.0, min(54.0, a.wide_mm))
    SY_MEM = not a.no_memory                                     # SY (TASK_231)
    print("object memory: %s (retry once per object, camera first; merge %.0f mm; gone if unseen in view within %.2f m) | "
          "detour that would take the body outside the line: refused (stop)" % (
              "ON" if SY_MEM else "OFF (--no-memory)", 1000 * MEM_MERGE, MEM_GONE_R))
    print("re-grip: turn when the first touch is wider than %.0f mm; a turned grip within %.0f mm of the first is kept "
          "(roughly square)" % (WIDE_MM, 1000 * SQUARE_TOL))
    print("put-down: the base slides %.3f m further toward the line (body %.3f m inside the tape), drop spot %.3f m beyond "
          "the line centre" % (PLACE_SHIFT, LANE_MARGIN - PLACE_SHIFT, DROP_OUT + PLACE_SHIFT))
    print("HELP call: type  help  + Enter in this terminal at any time%s | rescue target: %s" % (
        ", or say \"help\" (--voice)" if a.voice else "",
        "odom (%.2f, %+.2f) from %s" % (target_o[0], target_o[1], target_src) if target_o else "NONE (%s)" % target_src))
    if not a.dry:
        threading.Thread(target=help_listener, args=(n,), daemon=True).start()
        if a.voice:
            threading.Thread(target=voice_listener, args=(n, a.voice_model), daemon=True).start()
    n.jaw = {}                                                   # v7 r3 (sim): jaw joint positions from Isaac Sim's joint_states
    if not a.real:
        n.create_subscription(JointState, "joint_states", lambda m: n.jaw.update(zip(m.name, m.position)), 10)
    n.vision = Vision(n)                                         # v2: camera processing in its own thread
    n.vision.start()
    run_dir = os.path.join(HERE, "runs", time.strftime("clear_lane_v12_%Y-%m-%d_%H%M%S"))   # r2 (3): one folder per run
    os.makedirs(run_dir, exist_ok=True)
    if not a.real and a.truth and os.path.exists(a.truth):       # r2 (3) (sim): the arena this run used
        import shutil
        shutil.copy(a.truth, run_dir)
    n.rec = None
    if not a.no_rec and not a.dry:                               # v4: snapshots in the background
        n.rec = Recorder(n, run_dir)
        n.rec.start()
        print("recording snapshots to", n.rec.folder)
    n.reader = None
    if a.real:                                                   # v4: one arm read at each grab (own node, not spun)
        try:
            from servo_check import Reader
            n.reader = Reader(rclpy.create_node("clear_lane_v12_servo_read"), False)
        except (Exception, SystemExit) as e:  # noqa: BLE001
            print("servo read-back off:", e)
    ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    log_path = os.path.join(run_dir, os.path.basename(run_dir) + ".csv")   # r2 (3)
    logf = open(log_path, "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "state", "odom_x", "odom_y", "odom_yaw_deg", "lane_offset_of_robot", "note"])

    def mark(state, note=""):
        x, y = (n.pos or (float("nan"), float("nan")))
        off = lane_coords(n, x, y)[1] if n.lane_o and n.pos else float("nan")
        log.writerow([round(n.now(), 2), state, round(x, 3), round(y, 3), round(math.degrees(n.yaw or 0), 1),
                      round(off, 3), note])
        logf.flush()
        print("[%-8s] %s" % (state, note), flush=True)

    n.mark = mark                                                # v10: obstacle / detour lines from the helpers

    picker = None
    try:
        t0 = time.monotonic()
        while (n.yaw is None or n.cinfo is None or (S.USE_SIM_TIME and n.now() == 0)) and time.monotonic() - t0 < 15:
            time.sleep(0.1)
        if n.yaw is None or n.cinfo is None:
            print("missing odom / camera_info / clock - sim playing and landerpi_sim.launch.py running?"); return
        picker = PK.Picker(n)
        if not a.dry:
            n.boot_pose(); mark("INIT", "arm to the boot pose, gripper open")
        start = np.array(n.pos)
        n.start_xy = (float(start[0]), float(start[1]))          # v5b
        if not a.dry:                                            # v7: count the debris before starting
            counts = survey(n, mark)
            if cubes_auto and counts is not None:
                a.cubes = counts["lane"]                         # 0 = no limit (nothing counted: the looks decide)
                mark("SURVEY", "no --cubes given: the mission stops after %d block(s) cleared from the lane%s" % (
                    a.cubes, "" if a.cubes else " (0 counted: no limit)"))
        cleared, steps, placed_o, skip_look = 0, 0, [], False
        n.placed_o = placed_o                                    # v12 r18 (1): the same list (appended in place)
        while steps < MAX_STEPS:
            steps += 1
            goal = a.cubes - (n.goal_minus if cubes_auto else 0)   # v10: an obstacle the survey counted is not debris
            sy_done = cleared + (mem_count(n, "skipped") if SY_MEM else 0)   # SY (TASK_231 A): skipped objects count as handled
            if SY_MEM and a.cubes and sy_done >= goal and mem_open(n):       # ... but no DONE while one is pending / retry
                mem_log(n, mark, "goal %d reached (%d cleared + %d skipped) but objects are still open: no DONE yet" % (
                    goal, cleared, mem_count(n, "skipped")))
            if a.cubes and sy_done >= goal and not (SY_MEM and mem_open(n)):   # v4: target off -> done after N cubes
                n.stop()
                n.boot_pose()
                mark("DONE", "%d cube(s) cleared (goal %d%s): stopping here" % (
                    cleared, goal, ", %d counted object(s) turned out to be obstacles" % n.goal_minus if cubes_auto and n.goal_minus else ""))
                return
            if skip_look and not LOOK_AFTER_PLACE:          # v2: just placed - no stop, cruise on while the arm goes home
                skip_look = False
                why, note = cruise(n, mark, start)
                mark("CRUISE", "stopped: %s (%s)" % (why, note))
                if why in ("travel", "blocked"):                 # SY (TASK_231 D): "blocked" = detour refused
                    mark("ABORT", note); return
                if why == "cube":
                    color2, cube_o2, cz2 = n.cube_handoff
                    hc = sy_handle(n, picker, color2, cube_o2, cz2, placed_o, mark)   # SY (TASK_231): memory + retry around handle_cube
                    if hc == "lost":                                   # v4: look again
                        skip_look = False
                        continue
                    if not hc:
                        return
                    cleared += 1
                    mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                    skip_look = True
                continue                                    # 'target' / 'lost': the LOOK below decides
            r = n.look()
            if r is None:
                mark("ABORT", "no camera frame + TF"); return
            lane, cubes, T_out = r
            if not a.dry:                                            # v12 r13 (1): every LOOK into the whole-arena map
                rescue_map_update(n, cubes, mark, quiet=True)
                world_png(n, "LOOK")
            if SY_MEM and not a.dry:                                 # SY (TASK_231 A): still look -> memory; skipped ones out
                mem_feed(n, cubes, mark)
                if getattr(n, "rescan_why", None) and getattr(n, "rescan_done", None) != mem_count(n, "done"):
                    rescan(n, mark, n.rescan_why)                    # v11 r10 (1): at most one between two put-downs
                n.rescan_why = None
                cubes = mem_unskipped(n, cubes)
            target, lines = pick_cube(lane, cubes, T_out)
            seen = ", ".join("%s (%.2f, %+.2f)%s" % (c["color"], c["pos_fp"][0], c["pos_fp"][1],
                                                     " IN" if c["in_lane"] else " out") for c in cubes) or "none"
            mark("LOOK", "lane ok %s offset %s heading %s width %s | target %s | cubes: %s | flags: %s" % (
                lane.get("lane_ok"), lane.get("lane_offset"), lane.get("lane_heading_deg"), lane.get("lane_width"),
                lane.get("target_x"), seen, "; ".join(lane.get("flags", [])) or "-"))
            if a.dry:
                print("DRY: next state would be", "APPROACH %s cube" % target["color"] if target else
                      "PARK" if lane.get("target_x") and lane["target_x"] < PARK_SEE else "FOLLOW" if lane.get("lane_ok")
                      else "ABORT (no lane)")
                print("DRY: robot may sit up to %.3f m off the lane centre (body inside the lane)" % lane_limit(n))
                return
            if np.linalg.norm(np.array(n.pos) - start) > MAX_TRAVEL:
                mark("ABORT", "travelled more than %.1f m" % MAX_TRAVEL); return
            if n.lane_o is None:
                mark("ABORT", "lane never seen with both lines: can't keep the body inside it"); return
            for c in cubes:                                          # remember cubes already outside the lane
                if not c["in_lane"]:
                    o = P.to_odom(n, c["pos"][:2])
                    if all(math.hypot(o[0] - q[0], o[1] - q[1]) > 0.03 for q in placed_o):
                        placed_o.append((float(o[0]), float(o[1])))

            if SY_MEM:                                               # SY (TASK_231 A): the MEMORY chooses the next object
                e = mem_next(n)
                if e is None:
                    mem_log(n, mark, "decision: nothing open in the memory (the LOOK / cruise decide)")
                elif e["status"] == "retry1" or P.to_robot(n, e["o"])[0] <= HANDOFF_X + 0.03:
                    hc = sy_visit(n, picker, e, placed_o, mark)      # behind / beside / near / its retry: now
                    if hc is False:
                        return
                    if hc is True:
                        cleared += 1
                        mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                        skip_look = True
                    continue
                elif target is None:                                 # remembered further ahead, not in this frame
                    ae, ce = mem_lane(n, e)
                    gx, gy = lane_to_odom(n, ae - MEM_BACK_X, 0.0)
                    before = gap(n, gx, gy, n.lane_o[2])[0]
                    mem_log(n, mark, "decision: object %d remembered at (%.2f, %+.2f), %.2f m ahead, not in this LOOK: a step "
                            "toward it along the lane centre" % (e["id"], ae, ce, P.to_robot(n, e["o"])[0]))
                    left_, _ = drive(n, gx, gy, n.lane_o[2], max_step=APPROACH_STEP)
                    if before - left_ < 0.01:                        # no progress (e.g. a refused detour)
                        mem_fail(n, e, "cannot drive closer", mark, final=True)
                    continue
                else:
                    mem_log(n, mark, "decision: next object %d is ahead and in this LOOK: the normal approach" % e["id"])

            if target is not None:                                   # ---------- APPROACH ----------
                color, cz = target["color"], target["pos"][2]
                cx, cy = target["pos"][0], target["pos"][1]
                cube_o = P.to_odom(n, (cx, cy))
                if cx > HANDOFF_X + 0.03:                            # far: drive to it (continuous or a step)
                    if a.steps:
                        gx, gy, gyaw = goal_for(n, (cx, cy), (HANDOFF_X - 0.02, 0.0))
                        mark("APPROACH", "%s cube at %.2f m: step toward it" % (color, cx))
                        drive(n, gx, gy, gyaw, max_step=APPROACH_STEP)
                    else:
                        why, note = cruise(n, mark, start)
                        mark("CRUISE", "stopped: %s (%s)" % (why, note))
                        if why in ("travel", "blocked"):         # SY (TASK_231 D)
                            mark("ABORT", note); return
                        if why == "cube":                                   # no stop: straight into the approach
                            color2, cube_o2, cz2 = n.cube_handoff
                            hc = sy_handle(n, picker, color2, cube_o2, cz2, placed_o, mark)   # SY (TASK_231): memory + retry around handle_cube
                            if hc == "lost":                                   # v4: look again
                                skip_look = False
                                continue
                            if not hc:
                                return
                            cleared += 1
                            mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                            skip_look = True
                    continue
                if not a.steps:                                      # concurrent: drive + arm together
                    hc = sy_handle(n, picker, color, cube_o, cz, placed_o, mark)   # SY (TASK_231): memory + retry around handle_cube
                    if hc == "lost":                                   # v4: look again
                        skip_look = False
                        continue
                    if not hc:
                        return
                    cleared += 1
                    mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                    skip_look = True
                    continue
                mark("APPROACH", "%s cube at %.2f m: tracking it with the arm camera" % (color, cx))
                lost = 0
                for _ in range(30):                                  # aim -> look -> step, until in pick position
                    pred = P.to_robot(n, cube_o)
                    n.aim((pred[0], pred[1], cz))
                    r2 = n.look()
                    seen_c = match(r2[1], color, pred) if r2 else None
                    if seen_c:
                        cube_o, cz, lost = P.to_odom(n, seen_c["pos"][:2]), seen_c["pos"][2], 0
                    else:
                        lost += 1
                    cube_R = P.to_robot(n, cube_o)
                    gx, gy, gyaw = goal_for(n, cube_R, (GRASP_X, 0.0))
                    left, clamped = gap(n, gx, gy, gyaw)
                    mark("APPROACH", "%s cube at (%.3f, %+.3f)%s, %.3f m to go%s" % (
                        color, cube_R[0], cube_R[1], "" if seen_c else " (predicted)", left,
                        " (lane edge: the arm will reach sideways)" if clamped else ""))
                    if left < GRASP_TOL:
                        break
                    if lost >= LOST_MAX:
                        mark("APPROACH", "cube not seen %d looks in a row: last estimate (odometry)" % lost)
                        drive(n, gx, gy, gyaw, slow=True)
                        break
                    drive(n, gx, gy, gyaw, max_step=APPROACH_STEP, slow=left < 0.1)
                cube_R = P.to_robot(n, cube_o)                          # ---------- PICK ----------
                mark("PICK", "%s cube at (%.3f, %+.3f) base_link, z %.3f" % (color, cube_R[0], cube_R[1], cz))
                if not picker.pick(cube_R, cz):
                    mark("ABORT", "no IK solution for the pick"); return
                pos_r = lane_coords(n, *n.pos)[1]                       # ---------- PLACE ----------
                sgn = 1.0 if pos_r >= 0 else -1.0                      # the line nearer to the robot now
                side = "left" if sgn > 0 else "right"
                drop_o, moved = drop_spot(n, sgn, placed_o)
                mark("PLACE", "carrying the %s cube to the %s line (nearer, robot %+.3f m off centre)%s" % (
                    color, side, pos_r, " | spot moved along the lane: another cube there" if moved else ""))
                for _ in range(12):                                  # shift toward that line inside the lane, watch
                    drop_o, moved = drop_spot(n, sgn, placed_o)
                    drop_R = P.to_robot(n, drop_o)
                    n.aim((drop_R[0], drop_R[1], cz))
                    r2 = n.look()                                    # (re-measures the lane if both lines are seen)
                    note, blocked = "", False
                    if r2:
                        drop_o, moved = drop_spot(n, sgn, placed_o)
                        drop_R = P.to_robot(n, drop_o)
                        pt, dr = side_line_now(n, sgn)               # the side line, seen next to the spot?
                        la, lb = P.to_robot(n, pt), P.to_robot(n, (pt[0] + 0.3 * dr[0], pt[1] + 0.3 * dr[1]))
                        pred_y = la[1] + (drop_R[0] - la[0]) * (lb[1] - la[1]) / max(1e-6, lb[0] - la[0])
                        best = None
                        for ln in lane_lines_all(r2[0]):
                            y = y_at(ln, drop_R[0])
                            if abs(y - pred_y) < LINE_GATE and (best is None or abs(y - pred_y) < abs(best - pred_y)):
                                best = y
                        if best is not None:
                            drop_R = np.array([drop_R[0], best + sgn * DROP_OUT])
                            drop_o = P.to_odom(n, drop_R)
                            note = " | %s line seen at %+.3f m" % (side, best)
                        for c in r2[1]:                              # cubes on the floor at the spot (not the held one)
                            if c["pos"][2] > cz + 0.02:
                                continue
                            o = P.to_odom(n, c["pos"][:2])
                            if math.hypot(o[0] - drop_o[0], o[1] - drop_o[1]) < CLEAR_R:
                                placed_o.append((float(o[0]), float(o[1])))
                                note += " | %s cube at the spot: moving the spot along the lane" % c["color"]
                                blocked = True
                                break
                    along, _ = lane_coords(n, *n.pos)                # as far toward that line as the lane allows
                    gx, gy = lane_to_odom(n, along, sgn * lane_limit(n))
                    left, _ = gap(n, gx, gy, n.lane_o[2])
                    mark("PLACE", "drop spot (%.3f, %+.3f) robot frame, body %.3f m from its lane limit%s" % (
                        drop_R[0], drop_R[1], left, note))
                    if blocked:
                        continue
                    if left < GRASP_TOL:
                        break
                    drive(n, gx, gy, n.lane_o[2], max_step=APPROACH_STEP)
                ok = False
                base_R = P.to_robot(n, drop_o)                       # the last refined spot (DROP_OUT beyond the line)
                for out in (DROP_OUT, 0.035, 0.030):                 # closer to the line if the arm can't reach
                    R2 = np.array([base_R[0], base_R[1] - sgn * (DROP_OUT - out)])
                    ok = picker.place_at((float(R2[0]), float(R2[1])), cz)
                    if ok:
                        drop_o, drop_R = P.to_odom(n, R2), R2
                        break
                    mark("PLACE", "no IK at %.3f m beyond the line: trying closer" % out)
                if ok:
                    cleared += 1
                    placed_o.append((float(drop_o[0]), float(drop_o[1])))
                mark("PLACE", ("placed at (%.3f, %+.3f), %d cube(s) cleared" % (drop_R[0], drop_R[1], cleared)) if ok
                     else "no IK solution for the place - cube still held")
                if not ok:
                    return
                n.boot_pose()                                         # look again from here, go to the next one
                continue

            tx = lane.get("target_x")                                # ---------- PARK ----------
            if tx is not None and tx < PARK_SEE:
                gx, gy, gyaw = goal_for(n, (tx + TARGET_IN, lane.get("lane_offset") or 0.0), (0.0, 0.0))
                mark("PARK", "purple line %.2f m ahead: drive %.2f m into the target box" % (tx, tx + TARGET_IN))
                drive(n, gx, gy, gyaw)
                mark("DONE", "in the target box, %d cube(s) cleared" % cleared)
                return
            if not a.steps:                                            # ---------- CRUISE ----------
                why, note = cruise(n, mark, start)
                mark("CRUISE", "stopped: %s (%s)" % (why, note))
                if why in ("travel", "blocked"):                 # SY (TASK_231 D): "blocked" = detour refused
                    mark("ABORT", note); return
                if why == "cube":                                   # no stop: straight into the approach
                    color2, cube_o2, cz2 = n.cube_handoff
                    hc = sy_handle(n, picker, color2, cube_o2, cz2, placed_o, mark)   # SY (TASK_231): memory + retry around handle_cube
                    if hc == "lost":                                   # v4: look again
                        skip_look = False
                        continue
                    if not hc:
                        return
                    cleared += 1
                    mark("PLACE", "%d cube(s) cleared - straight on to the next one" % cleared)
                    skip_look = True
                continue
            off = lane.get("lane_offset") or 0.0                       # ---------- FOLLOW (--steps) ----------
            gx, gy, gyaw = goal_for(n, (STEP, off), (0.0, 0.0))
            mark("FOLLOW", "step %.2f m toward the lane centre (offset %+.3f m)" % (STEP, off))
            drive(n, gx, gy, gyaw)
        mark("ABORT", "too many steps")
    except HelpCalled:                                           # v9 STAGE B
        try:
            help_response(n, picker or PK.Picker(n), mark, target_o)
            rescue_go(n, picker or PK.Picker(n), mark)              # v12 r1: STAGE C
        except KeyboardInterrupt:
            mark("ABORT", "Ctrl+C")
    except KeyboardInterrupt:
        mark("ABORT", "Ctrl+C")
    finally:
        n.stop()
        if SY_MEM and not a.dry:                                 # SY (TASK_231 B): the skipped objects at the end
            try:
                mem_report(n, mark)
            except Exception as e:  # noqa: BLE001
                print("memory report failed:", e)
        logf.close()
        print("log:", log_path)
        if getattr(n, "rec", None) is not None:
            n.rec.drain()
            print("snapshots:", n.rec.folder)
        ex.shutdown()                    # stop the spin thread before exit (else: "terminate called ... Aborted")
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

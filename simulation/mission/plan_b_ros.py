"""ROS 2 adapter for the opt-in Plan B mission."""
import csv
import math
import time
from pathlib import Path
from threading import Thread

import clear_lane_v11 as v11
import cow_find
import numpy as np

from plan_b import (BACK, FRONT, HALF_WIDTH, TAPE_HALF, Floor, Footprint, Incomplete,
                    Lane, Observation, PlanB, Pose, Target, in_drop_zone, wrap)

# v12 r7 cow grasp geometry and the real r11 contact limit for the cow's body.
COW_TIP_HEIGHT = 0.045
COW_PRE_LIFT = 0.075
COW_SQUEEZE = 15
COW_CONTACT_MAX = 320
COW_GRIP_CLOSE = 540
POSE_TOL = 0.009
ARM_TOL = 16
LOW_DEBRIS = 0.008
SURVEY_FORWARD = [500, *v11.SURVEY[1:]]
NEAR_LOOK = [500, 665, 145, 42, 500]
CARRY_NEAR = [500, 600, 250, 42]
ARM_NAMES = tuple(f"joint{i}" for i in range(1, 6))


class MissionNode(v11.Mission):
    def __init__(self):
        self.odometry = None
        self.arm_times = {}
        self.jaw_feedback = 0
        self.jaw = {}
        self.rec = None
        super().__init__()

    def on_odom(self, message):
        super().on_odom(message)
        self.odometry = (time.monotonic(), Pose(*self.pos, self.yaw))

    def on_arm(self, message):
        super().on_arm(message)
        stamp = time.monotonic()
        self.arm_times.update((name, stamp) for name in message.name if name in ARM_NAMES)

    @property
    def arm_feedback(self):
        return min(self.arm_times.get(name, 0) for name in ARM_NAMES)

    def on_jaws(self, message):
        joints = dict(zip(message.name, message.position))
        if all(name in joints for name in ("left_jaw_joint", "right_jaw_joint")):
            self.jaw = joints
            self.jaw_feedback = time.monotonic()

    def wait(self, seconds):
        t0 = self.now()
        deadline = time.monotonic() + max(10, seconds * 18)
        while self.now() - t0 < seconds:
            if not v11.rclpy.ok() or time.monotonic() >= deadline:
                raise Incomplete("ROS clock or executor stopped during a wait")
            time.sleep(0.01)


class Robot:
    def __init__(self, node, cfg, real, events):
        self.n = node
        self.cfg = cfg
        self.real = real
        self.events = events
        self.floor = Floor()
        self.lane = None
        self.last_frame = None
        self.last_points = None
        self.last_stamp = None
        self.carry_tip = None
        self.carried = None
        self.last_cow = None
        self.deadline = time.monotonic() + cfg.max_seconds
        self.grip_open = v11.REAL_GRIP_OPEN if real else v11.PK.GRIP_OPEN
        self.picker = v11.PK.Picker(node)

    def mark(self, state, note):
        pose = self.n.odometry[1] if self.n.odometry else Pose(math.nan, math.nan, math.nan)
        self.events.writerow([round(self.n.now(), 3), state, pose.x, pose.y, math.degrees(pose.yaw), note])
        print(f"[{state}] {note}", flush=True)

    def stop(self):
        self.n.stop()

    def pose(self):
        if time.monotonic() >= self.deadline:
            raise Incomplete("mission time limit reached")
        reading = self.n.odometry
        if reading is None or time.monotonic() - reading[0] > 0.55:
            raise Incomplete("odometry feedback missing or stale")
        pose = reading[1]
        if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw)):
            raise Incomplete("odometry feedback invalid")
        return pose

    def start(self, entry):
        self.arm(SURVEY_FORWARD, self.grip_open)
        frame = self.capture("entry", self.frame_data)
        pose, _, rgb, depth, K, T, _ = frame
        lane = v11.detect_lane(rgb, depth, K, T, self.n.depth_encoding)
        if not lane.get("lane_ok") or lane.get("lane_width") is None:
            raise Incomplete("both yellow tape edges must be visible at the entry")
        heading = wrap(pose.yaw + math.radians(lane["lane_heading_deg"]))
        center = pose.world((lane["x_ref"], lane["lane_offset"]))
        self.lane = Lane(Pose(*center, heading), lane["lane_width"])
        if abs(wrap(heading - entry.yaw)) > math.radians(self.cfg.heading) or not self.lane.base_inside(
                entry.xy, entry.yaw, self.cfg.clearance):
            raise Incomplete("recorded entry pose does not face inside the yellow lane")
        drop = self.cfg.drop_offset
        if not self.tip_poses((-drop[0], -drop[1]), COW_TIP_HEIGHT + 0.005, COW_PRE_LIFT):
            raise Incomplete("entry drop center is outside the arm's IK workspace")
        self.mark("LANE", f"yellow tape centerlines {self.lane.width:.3f} m apart")
        return self.lane

    def arm(self, pulses=None, grip=None, holding=False):
        self.pose()
        if grip is not None and self.real and not 200 <= grip <= 700:
            raise Incomplete("gripper command outside 200–700 pulses")
        duration = 0.55
        if pulses is not None:
            if not all(lo <= p <= hi for p, (lo, hi) in zip(pulses, v11.G.P_LIM)):
                raise Incomplete("arm move outside servo limits")
            if time.monotonic() - self.n.arm_feedback > 0.75:
                raise Incomplete("arm joint feedback missing or stale")
            rate = v11.CARRY_SPEED if holding else v11.AIM_SPEED
            duration = max(duration, max(abs(a - b) for a, b in zip(pulses, self.n.pulses())) / rate)
        self.picker.send(pulses, grip, duration)
        if pulses is not None and (time.monotonic() - self.n.arm_feedback > 0.75
                or max(abs(a - b) for a, b in zip(pulses, self.n.pulses())) > ARM_TOL):
            raise Incomplete("arm did not reach the commanded pose")

    def aim(self, xy, height=0.03):
        x, y = self.pose().local(xy)
        seed = list(v11.BOOT)
        seed[0] = 500 + math.atan2(y, x - v11.G.AX) / v11.G.RAD_PER_PULSE
        point = [x, y, height - v11.BASE_UP]
        pulses = v11.G.gaze_pose(point, seed)
        if pulses is None:
            return False
        self.arm(pulses)
        return True

    def capture(self, tag, process):
        """Acquire after a full stop and retry while stationary if depth or TF is unavailable."""
        self.stop()
        self.n.wait(v11.SETTLE)
        after = self.n.now()
        for _ in range(3):
            frame = self.n.frame(newer_than=after, timeout=3.0, stop_first=False)
            if frame is None:
                continue
            after = frame[2]
            self.last_frame = frame
            result = process(frame)
            if result is not None and 0 <= self.n.now() - frame[2] <= self.cfg.camera_age:
                self.last_stamp = frame[2]
                if self.n.rec is not None:
                    pose, _, _, _, _, T, T_out = result
                    rgb, depth, stamp = frame
                    self.n.rec.snap(tag, (stamp, rgb, depth, T, T_out), (pose.x, pose.y, pose.yaw))
                return result
        raise Incomplete(f"could not reacquire a fresh RGB-D frame and camera transform ({tag})")

    def frame_data(self, frame):
        r, d, stamp = frame
        current = self.pose()
        pose = Pose(*self.n.pose_at(stamp))
        if math.dist(current.xy, pose.xy) > POSE_TOL or abs(wrap(current.yaw - pose.yaw)) > math.radians(2):
            return None
        transform = v11.cam_pose(self.n, d)
        if transform is None:
            return None
        if time.monotonic() - self.n.arm_feedback > 0.75:
            return None
        T, T_out = transform
        self.n.depth_encoding = d.encoding
        K = np.asarray(self.n.cinfo.k).reshape(3, 3)
        return pose, stamp, v11.img_to_np(r), v11.img_to_np(d), K, T, T_out

    def update_floor(self, frame):
        pose, stamp, _, depth, K, T, _ = frame
        depth = v11.depth_m(depth, self.n.depth_encoding)
        rows, cols = np.nonzero(np.isfinite(depth) & (depth >= (0.15 if self.real else 0.10)) & (depth <= 1.35))
        z = depth[rows, cols]
        rays = np.column_stack(((cols - K[0, 2]) * z / K[0, 0],
                                (rows - K[1, 2]) * z / K[1, 1], z))
        points = rays @ T[:3, :3].T + T[:3, 3]
        plane = v11.floor_plane(points, iters=50)
        if plane is None:
            return False
        h = points @ plane[0] + plane[1]
        self.last_points = (stamp, points, h)
        x, y = points[:, 0], points[:, 1]
        base = (x >= -BACK) & (x <= FRONT) & (np.abs(y) <= HALF_WIDTH)
        body = base & (h > LOW_DEBRIS)
        if self.carry_tip is not None:
            tip = self.carry_tip
            body |= (np.hypot(x - tip[0], y - tip[1]) < 0.085) & (h > tip[2] - 0.045 + v11.BASE_UP)
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        world = np.column_stack((pose.x + c * x - s * y, pose.y + s * x + c * y))
        indices = np.floor(world / self.floor.resolution).astype(int)
        floor = indices[(np.abs(h) < 0.005) & ~base]
        raised = indices[(h >= LOW_DEBRIS) & ~body]
        floor_cells, floor_counts = np.unique(floor, axis=0, return_counts=True)
        occupied_cells, counts = np.unique(raised, axis=0, return_counts=True)
        # A few ground pixels at the edge of an occupied cell cannot erase it.
        hits = {tuple(i) for i in occupied_cells}
        self.floor.cells.update((tuple(i), (stamp, False)) for i, count in zip(floor_cells, floor_counts)
                                if count >= 3 and tuple(i) not in hits)
        self.floor.cells.update((tuple(i), (stamp, True)) for i, count in zip(occupied_cells, counts) if count >= 2)
        return True

    def look(self, tag, targets=False, cow_hint=None):
        def process(frame):
            data = self.frame_data(frame)
            return data if data is not None and self.update_floor(data) else None

        frame = self.capture(tag, process)
        pose, stamp, rgb, depth, K, T, T_out = frame
        if not targets:
            return Observation(pose)
        normal_white = cow_find.WHITE_MIN
        try:
            if self.real and cow_hint is not None and math.dist(pose.xy, cow_hint) <= 0.35:
                cow_find.WHITE_MIN = 0.03  # v12 r9 close-view threshold, gated to the known position
            cow, _ = v11.find_cow(rgb, depth, K, T, self.n.depth_encoding, T_out_base=T_out)
        finally:
            cow_find.WHITE_MIN = normal_white
        if cow:
            cow = Target(pose.world(cow["pos"][:2]), cow["length"], cow["width"], cow["height"],
                         wrap(pose.yaw + math.radians(cow["heading_deg"])))
            if cow_hint is not None and math.dist(cow.xy, cow_hint) > 0.085:
                cow = None
        blocks, _ = v11.find_blocks(depth, K, T, self.n.depth_encoding, T_out_base=T_out, out_frame="base_link")
        debris = []
        for block in blocks:
            x, y = block["pos"][:2]
            if x <= FRONT and abs(y) <= HALF_WIDTH:
                continue
            target = Target(pose.world((x, y)), block["length"], block["width"], block["top_z"],
                            wrap(pose.yaw + math.radians(block["heading_out_deg"])))
            if self.is_cow_fragment(target, cow, stamp):
                continue
            debris.append(target)
        if self.n.now() - stamp > self.cfg.camera_age:
            return None
        if cow is not None:
            self.last_cow = (cow, stamp)
        return Observation(pose, cow, tuple(debris), stamp if cow is not None else None)

    def is_cow_fragment(self, block, cow, stamp):
        if cow is None and self.last_cow is not None and 0 <= stamp - self.last_cow[1] <= 10:
            cow = self.last_cow[0]
        if cow is None:
            return False
        along, lateral = Pose(*cow.xy, cow.yaw).local(block.xy)
        return abs(along) <= 0.062 and abs(lateral) <= 0.029

    def observe(self, aim=None):
        self.stop()
        if aim is None:
            # The survey camera reaches down the lane. The lower looks cover
            # its blind region beside the bumper and between it and the survey.
            views = []
            for pulses in (SURVEY_FORWARD, v11.BOOT, NEAR_LOOK):
                self.arm(pulses)
                seen = self.observe_frame("search")
                if views and math.dist(views[0].pose.xy, seen.pose.xy) > POSE_TOL:
                    raise Incomplete("base moved during the stopped lane survey")
                views.append(seen)
            cow_view = next((view for view in reversed(views) if view.cow is not None), None)
            blocks = []
            for view in reversed(views):
                for block in view.debris:
                    if cow_view is not None and self.is_cow_fragment(block, cow_view.cow, cow_view.cow_stamp):
                        continue
                    if not any(math.dist(known.xy, block.xy) <= 0.025 for known in blocks):
                        blocks.append(block)
            return Observation(views[-1].pose, cow_view.cow if cow_view else None, tuple(blocks),
                               cow_view.cow_stamp if cow_view else None)
        hint = aim if self.last_cow and math.dist(aim, self.last_cow[0].xy) <= 0.045 else None
        if not self.aim(aim):
            self.arm(v11.BOOT)
        seen = self.observe_frame("approach", hint)
        found_target = seen.cow is not None if hint is not None else any(
            math.dist(block.xy, aim) < 0.05 for block in seen.debris)
        if not found_target:
            distance = math.dist(seen.pose.xy, aim)
            self.arm(NEAR_LOOK if distance <= 0.25 else v11.BOOT)
            seen = self.observe_frame("approach_reacquire", hint)
        return seen

    def observe_frame(self, tag, hint=None):
        for _ in range(2):
            seen = self.look(tag, targets=True, cow_hint=hint)
            if seen is not None:
                return seen
        raise Incomplete("cow and debris detections became stale during processing")

    def floor_age(self, strict=False):
        self.pose()
        if self.last_stamp is None or self.n.now() - self.last_stamp > self.cfg.camera_age:
            return 0.0
        # A position hidden by the near edge or carry pose needs recent supporting views.
        return min(self.cfg.floor_age, 10.0) if strict else self.cfg.floor_age

    def pickup_path(self, seen, cow):
        stamp = seen.cow_stamp
        status = self.floor.pickup(seen.pose, cow, self.cfg.grasp_distance, self.cfg.clearance,
                                   self.floor_age(), self.n.now())
        if status == "uncertain floor visibility":
            self.arm(NEAR_LOOK)
            self.look("pickup_floor_near")
            self.arm(v11.BOOT)
            self.look("pickup_floor_middle")
            status = self.floor.pickup(seen.pose, cow, self.cfg.grasp_distance, self.cfg.clearance,
                                       self.floor_age(), self.n.now())
        if status == "clear" and (stamp is None or self.n.now() - stamp > self.cfg.camera_age):
            fresh = self.observe(cow.xy)
            if fresh.cow is None or math.dist(fresh.cow.xy, cow.xy) > 0.018:
                return "cow changed or view uncertain"
            return self.floor.pickup(fresh.pose, fresh.cow, self.cfg.grasp_distance, self.cfg.clearance,
                                     self.floor_age(), self.n.now())
        return status

    def observe_turn_sides(self):
        # Before the final approach step, look at the floor that will be
        # alongside the chassis at the pickup pose and hidden during the turn.
        for turntable in (125, 750, 869):
            self.arm([turntable, *CARRY_NEAR[1:], 500])
            self.look("turn_floor_before_pickup")

    def footprint(self):
        if self.carry_tip is None:
            return Footprint()
        x, y = self.carry_tip[:2]
        radius = math.hypot(0.061, 0.025) + 0.018
        return Footprint(max(FRONT, x + radius), max(HALF_WIDTH, abs(y) + radius), max(BACK, radius - x))

    def move(self, goal, yaw, carry=False, forward_only=False, pickup=None, watching=None):
        self.stop()
        if carry:
            self.require_hold("before return move")
        if watching is not None:
            self.require_hold("before debris placement move")
        start = self.pose()
        if abs(wrap(start.yaw - yaw)) > math.radians(self.cfg.heading):
            raise Incomplete("drive heading outside tolerance")
        if not self.lane.base_inside(goal, yaw, self.cfg.clearance):
            raise Incomplete("drive would cross the tape")
        dx, dy = start.local(goal)
        if forward_only and dx <= 0:
            raise Incomplete("forward return would require reversing")
        if not carry and watching is None:
            # Near view for the bumper; forward obstructions were seen in the survey or pickup view.
            if abs(dy) > abs(dx) or dx < 0:
                bearing = math.degrees(math.atan2(dy, dx))
                j1 = np.clip(500 + bearing / 0.24, *v11.G.P_LIM[0])
                self.arm([j1, *NEAR_LOOK[1:]])
            else:
                self.arm(NEAR_LOOK)
        self.look("return_floor" if carry else "drive_floor")
        if math.dist(start.xy, self.pose().xy) > POSE_TOL:
            raise Incomplete("base moved while stationary clearance was being checked")
        self.require_drive_clear(start, goal, carry, pickup)
        try:
            self.drive_feedback(start, goal, yaw, carry or watching is not None, forward_only)
        finally:
            self.stop()
        if carry or watching is not None:
            self.require_hold("after checked drive")

    def require_drive_clear(self, start, goal, carry, pickup):
        def status():
            now, age = self.n.now(), self.floor_age(strict=carry)
            checks = [self.floor.drive(start, goal, Footprint(), self.cfg.clearance, age, now)]
            if carry:
                checks.append(self.floor.drive(start, goal, self.footprint(), self.cfg.clearance, age, now))
            if pickup is not None:
                checks.append(self.floor.pickup(start, pickup, self.cfg.grasp_distance, self.cfg.clearance, age, now))
            return next((item for item in ("blocked", "uncertain floor visibility") if item in checks), "clear")

        proof = status()
        if proof == "uncertain floor visibility":
            if carry:
                self.low_carry_view("return_reacquire")
            else:
                self.look("floor_reacquire")
            proof = status()
        if proof != "clear":
            raise Incomplete(f"{'return' if carry else 'outbound'} path {proof}")

    def drive_feedback(self, start, goal, yaw, watch_grip, forward_only):
        if math.dist(start.xy, goal) < POSE_TOL:
            return
        deadline = time.monotonic() + 18.0
        distance = math.dist(start.xy, goal)
        while time.monotonic() < deadline:
            pose = self.pose()
            if math.dist(start.xy, pose.xy) > distance + self.cfg.clearance:
                raise Incomplete("base traveled past the checked move")
            x, y = pose.local(goal)
            error = math.hypot(x, y)
            if error <= POSE_TOL:
                return
            if forward_only and x <= 0:
                raise Incomplete("base passed the return waypoint")
            if watch_grip and not self.real and not self.grip_holding():
                raise Incomplete("object lost from the jaws during a drive")
            request = v11.Twist()
            error_yaw = wrap(yaw - pose.yaw)
            if abs(error_yaw) > math.radians(self.cfg.heading):
                raise Incomplete("base heading drifted during a checked drive")
            speed = min(0.10, max(0.08 if self.real else 0.045, 2.0 * error))
            if forward_only:
                request.linear.x = speed
                error_yaw += max(-0.09, min(0.09, 1.7 * y))
            else:
                request.linear.x, request.linear.y = speed * x / error, speed * y / error
            request.angular.z = max(-0.30, min(0.30, 2 * error_yaw))
            self.n.cmd.publish(request)
            time.sleep(0.025)
        raise Incomplete("base made insufficient odometry progress on a checked move")

    def grip_holding(self, cow=False):
        if not self.real and time.monotonic() - self.n.jaw_feedback > 0.75:
            return False
        held, pulse, _ = v11.holding(self.n)
        return held is True and (not self.real or not cow or pulse <= COW_CONTACT_MAX)

    def require_hold(self, phase):
        if not self.grip_holding(cow=self.carried == "cow"):
            raise Incomplete(f"confirmed hold lost or feedback unavailable {phase}")

    def tip_poses(self, xy, height, lift):
        x, y = xy
        a = (x - v11.G.AX, y, height - v11.BASE_UP + v11.G.ZOFF)
        low = v11.ik_tip(self.picker, a, v11.PK.PITCH, v11.PK.PITCH_RANGE)
        high = v11.ik_tip(self.picker, (a[0], a[1], a[2] + lift), v11.PK.PITCH, v11.PK.PITCH_RANGE) if low else None
        if low and high and all(lo <= p <= hi for pulses in (low, high) for p, (lo, hi) in zip(pulses, v11.G.P_LIM)):
            return list(low), list(high)
        return None

    def grip(self, target, height, lift, cow):
        pose = self.pose()
        pair = self.tip_poses(pose.local(target.xy), height, lift)
        if not pair:
            self.mark("GRASP", "no IK for grasp and vertical lift")
            return False
        low, high = pair
        high[4] = self.n.pulses()[4]
        self.arm(high, self.grip_open)
        wrist = v11.wrist_for_faces(self.n, math.degrees(wrap(target.yaw - pose.yaw)),
                                    long_=cow or target.length - target.width > 0.012)
        if wrist is None:
            self.mark("GRASP", "wrist alignment feedback unavailable")
            return False
        low[4] = high[4] = wrist[0]
        self.arm(high)
        self.arm(low)
        if self.real:
            old = v11.CONTACT_LIMIT, v11.CONTACT_SQUEEZE
            try:
                v11.CONTACT_LIMIT = COW_CONTACT_MAX + 20 if cow else 560
                if cow:
                    v11.CONTACT_SQUEEZE = COW_SQUEEZE
                held, pulse, _, _ = v11.close_to_contact(self.n, self.picker)
            finally:
                v11.CONTACT_LIMIT, v11.CONTACT_SQUEEZE = old
            held = held is True and pulse is not None and (not cow or pulse <= COW_CONTACT_MAX)
        else:
            v11.PK.GRIP_CLOSE = COW_GRIP_CLOSE if cow else 560
            self.arm(grip=v11.PK.GRIP_CLOSE)
            held = self.grip_holding()
        if held:
            self.arm(high, holding=True)
            held = self.grip_holding(cow=cow)
        if not held:
            self.arm(grip=self.grip_open)
            self.arm(high)
            return False
        self.carried = "cow" if cow else "debris"
        return True

    def grasp(self, target):
        if not self.grip(target, COW_TIP_HEIGHT, COW_PRE_LIFT, cow=True):
            return False
        q5 = self.n.pulses()[4]
        # Keep the lifted cow close to the chassis. The wrist can rotate independently
        # of the camera; choose the carry orientation that opens its view of the floor.
        options = []
        for offset in (0, 188, -188):
            wrist = q5 + offset
            if not 0 <= wrist <= 1000:
                continue
            pulses = [*v11.BOOT[:4], wrist]
            self.arm(pulses, holding=True)
            self.carry_tip = v11.G.tip_pos(pulses)
            if not self.grip_holding(cow=True):
                return self.reset_lost_grasp()
            self.look("carry_view")
            raw_depth = self.last_frame[1]
            depth = v11.depth_m(v11.img_to_np(raw_depth), raw_depth.encoding)
            options.append((np.mean(np.isfinite(depth) & (depth > 0.15)), -abs(offset), wrist))
        wrist = max(options)[2]
        carry = [*v11.BOOT[:4], wrist]
        self.arm(carry, holding=True)
        self.carry_tip = v11.G.tip_pos(carry)
        self.carry_wrist = wrist
        if not self.grip_holding(cow=True):
            return self.reset_lost_grasp()
        return True

    def low_carry_view(self, tag):
        pulses = [*CARRY_NEAR, self.carry_wrist]
        self.arm(pulses, holding=True)
        self.carry_tip = v11.G.tip_pos(pulses)
        self.require_hold("after adjusting the carry camera")
        self.look(tag)
        pulses = [*v11.BOOT[:4], self.carry_wrist]
        self.arm(pulses, holding=True)
        self.carry_tip = v11.G.tip_pos(pulses)
        self.require_hold("after restoring the carry pose")
        self.look(tag + "_forward")

    def reset_lost_grasp(self):
        self.carried = self.carry_tip = None
        self.arm(grip=self.grip_open)
        return False

    def clear_debris(self, target, lane):
        pose = self.pose()
        x, y = pose.local(target.xy)
        if abs(y) > 0.09:
            shift = math.copysign(abs(y) - 0.075, y)
            goal = pose.world((0, shift))
            if not lane.base_inside(goal, pose.yaw, self.cfg.clearance):
                raise Incomplete("closest debris is outside the usable arm reach")
            self.move(goal, pose.yaw)
            pose = self.pose()
        seen = self.observe(target.xy)
        block = min(seen.debris, key=lambda b: math.dist(b.xy, target.xy), default=None)
        if block is None or math.dist(block.xy, target.xy) > 0.045 or (
                seen.cow is not None and math.dist(seen.cow.xy, block.xy) < 0.045):
            raise Incomplete("nearest debris could not be confirmed apart from the cow")
        side = 1 if lane.center.local(block.xy)[1] >= 0 else -1
        for direction in (side, -side):
            self.arm([125 if direction < 0 else 869, *NEAR_LOOK[1:]])
            self.look("debris_side_before_lift")
        fresh = self.observe(block.xy)
        match = min(fresh.debris, key=lambda b: math.dist(b.xy, block.xy), default=None)
        if match is None or math.dist(match.xy, block.xy) > 0.025:
            raise Incomplete("debris position changed before grasp")
        block = match
        tip = max(v11.GRASP_TIP_MIN, block.height - v11.GRIP_DEPTH_MAX)
        if not self.grip(block, tip, v11.PK.PRE_UP, cow=False):
            raise Incomplete("nearest debris could not be grasped")
        self.arm(v11.BOOT, holding=True)
        self.carry_tip = v11.G.tip_pos(v11.BOOT)
        self.require_hold("after lifting debris")
        pose = self.pose()
        along, offset = lane.center.local(pose.xy)
        radius = math.hypot(block.length, block.width) / 2 + 0.008
        outside = lane.width / 2 + TAPE_HALF + radius + 0.012
        side_limit = lane.width / 2 - TAPE_HALF - HALF_WIDTH - self.cfg.clearance - 0.007
        for direction in (side, -side):
            if side_limit <= 0:
                break
            side_goal = lane.center.world((along, side_limit * direction))
            drop = lane.center.world((along + 0.06, direction * outside))
            nominal = Pose(*side_goal, pose.yaw)
            if not self.tip_poses(nominal.local(drop), tip + v11.RELEASE_DROP, v11.PK.PRE_UP):
                continue
            self.look("debris_side")
            if self.floor.query(pose, math.dist(pose.xy, drop) + radius,
                                lambda p: math.dist(p, pose.local(drop)) <= radius,
                                self.floor_age(), self.n.now()) != "clear":
                continue
            if self.floor.drive(pose, side_goal, Footprint(), self.cfg.clearance,
                                self.floor_age(), self.n.now()) != "clear":
                continue
            self.move(side_goal, pose.yaw, watching=block)
            self.drop(drop, tip + v11.RELEASE_DROP, v11.PK.PRE_UP, cow=False)
            seen = self.observe(drop)
            nearby = [b for b in seen.debris if math.dist(b.xy, drop) < 0.08]
            if not nearby or any(lane.intersects(b) for b in nearby):
                raise Incomplete("debris release fully outside the tape could not be verified")
            self.mark("DEBRIS_PLACED", "fresh view confirmed debris fully outside the yellow tape")
            self.arm(v11.BOOT)
            # Recover the original cross-lane position before resuming the straight search.
            self.move(lane.center.world((along, offset)), pose.yaw)
            return
        raise Incomplete("no checked, reachable debris drop spot outside the tape")

    def turn(self, yaw):
        self.require_hold("before checking turn clearance")
        self.stop()
        pose = self.pose()
        self.look("turn_clearance")

        def clearance():
            now, age = self.n.now(), self.floor_age()
            checks = [self.floor.turn(pose, shape, self.cfg.clearance, age, now)
                      for shape in (Footprint(), self.footprint())]
            return next((item for item in ("blocked", "uncertain floor visibility") if item in checks), "clear")

        proof = clearance()
        if proof == "uncertain floor visibility":
            self.low_carry_view("turn_reacquire")
            proof = clearance()
        if proof != "clear":
            raise Incomplete(f"turnaround {proof} for chassis, arm and cow")
        self.mark("TURN_CHECK", "observed clearance for the full turn sweep")
        deadline = time.monotonic() + 65.0
        direction = math.copysign(1, wrap(yaw - pose.yaw))
        last_hold_check = pose.yaw
        try:
            while time.monotonic() < deadline:
                current = self.pose()
                if math.dist(pose.xy, current.xy) > self.cfg.clearance:
                    raise Incomplete("base drifted beyond the checked turnaround center")
                error = wrap(yaw - current.yaw)
                if abs(error) <= math.radians(min(2, self.cfg.heading / 2)):
                    return
                if self.real and abs(wrap(current.yaw - last_hold_check)) >= math.radians(30):
                    self.stop()
                    self.require_hold("during turnaround")
                    last_hold_check = current.yaw
                elif not self.real and not self.grip_holding(cow=True):
                    raise Incomplete("cow lost during turnaround")
                request = v11.Twist()
                request.angular.z = math.copysign(min(0.52, max(0.14, 1.5 * abs(error))),
                                                    direction if abs(error) > 2.7 else error)
                self.n.cmd.publish(request)
                time.sleep(0.025)
        finally:
            self.stop()
        raise Incomplete("turnaround heading did not converge")

    def drop(self, goal, height, lift, cow):
        pair = self.tip_poses(self.pose().local(goal), height, lift)
        if pair is None:
            raise Incomplete("release pose outside the arm's reach; object still held")
        low, high = pair
        low[4] = high[4] = self.n.pulses()[4]
        self.require_hold("before lowering for release")
        self.arm(high, holding=True)
        self.arm(low, holding=True)
        self.arm(grip=self.grip_open)
        self.arm(high)
        self.carried = self.carry_tip = None
        if self.real:
            pulse, _ = self.n.reader.read(10, tries=2)
            opened = pulse is not None and abs(pulse - self.grip_open) <= 18
        else:
            gap = v11.sim_gap(self.n)
            opened = (gap is not None and time.monotonic() - self.n.jaw_feedback <= 0.75
                      and gap[0] >= v11.JAW_OPEN_GAP - 0.009)
        if not opened:
            raise Incomplete(f"{'cow' if cow else 'debris'} release could not be verified from jaw feedback")

    def placement_view(self, goal):
        if not self.aim(goal, 0.025):
            self.arm(v11.BOOT)
        seen = self.look("placement_confirmation", targets=True, cow_hint=goal)
        if not seen or seen.cow is None:
            return None
        cow = seen.cow
        stamp, points, heights = self.last_points
        if stamp != self.last_stamp:
            return None
        x, y = seen.pose.local(cow.xy)
        angle = cow.yaw - seen.pose.yaw
        dx, dy = points[:, 0] - x, points[:, 1] - y
        along = math.cos(angle) * dx + math.sin(angle) * dy
        across = -math.sin(angle) * dx + math.cos(angle) * dy
        feet = (abs(along) <= 0.068) & (abs(across) <= 0.034) & (heights >= LOW_DEBRIS) & (heights <= 0.024)
        if feet.sum() < 8:
            self.mark("PLACEMENT_VIEW", "insufficient depth evidence that the cow contacts the floor")
            return None
        return cow

    def place(self, goal, entry):
        self.stop()
        if not self.lane.base_inside(self.pose().xy, self.pose().yaw, 0.0):
            raise Incomplete("entry stop outside the tape")
        if not in_drop_zone(entry, Target(goal, 0, 0, 0, entry.yaw), self.cfg):
            raise Incomplete("entry drop footprint cannot fit in the configured zone")
        self.look("entry_drop_floor")
        pose = self.pose()
        free = self.floor.query(pose, math.dist(pose.xy, goal) + 0.09,
                                lambda p: math.dist(p, pose.local(goal)) <= 0.069,
                                self.floor_age(), self.n.now())
        if free == "uncertain floor visibility":
            self.low_carry_view("entry_floor_reacquire")
            free = self.floor.query(pose, math.dist(pose.xy, goal) + 0.09,
                                    lambda p: math.dist(p, pose.local(goal)) <= 0.069,
                                    self.floor_age(), self.n.now())
        if free != "clear":
            raise Incomplete(f"entry drop area {free}")
        self.drop(goal, COW_TIP_HEIGHT + 0.005, COW_PRE_LIFT, cow=True)
        self.mark("RELEASE", "gripper open confirmed, arm retracted above the drop point")
        first = self.placement_view(goal)
        self.n.wait(0.35)
        second = self.placement_view(goal)
        if first is None or second is None or math.dist(first.xy, second.xy) > 0.020:
            raise Incomplete("released cow was not confirmed stationary on the floor")
        for cow in (first, second):
            if not in_drop_zone(entry, cow, self.cfg) or not 0.045 <= cow.height <= 0.095:
                raise Incomplete("released cow was not confirmed resting inside the entry drop zone")
        self.mark("PLACEMENT", f"two floor observations confirmed cow at {entry.local(second.xy)} m in the entry frame")


def launch(real, record, cfg):
    if real:
        print("REAL LanderPi wheels and arm. Put the robot on the floor with a person at the power switch.")
        print("Use the battery or the bench supply. Run the IK launch in its own shell.")
        if input("Type YES to continue: ").strip() != "YES":
            return 2
    if v11.SignalHandlerOptions is not None:
        v11.rclpy.init(signal_handler_options=v11.SignalHandlerOptions.NO)
    else:
        v11.rclpy.init()
    v11.S.USE_SIM_TIME = not real
    v11.REAL = real
    v11.BF.H_BLOCK = (0.010, v11.BF.H_BLOCK[1])
    if real:
        v11.G.P_LIM[0] = (v11.G.P_LIM[0][0], v11.REAL_J1_MAX)
    node = MissionNode()
    executor = v11.SingleThreadedExecutor()
    executor.add_node(node)
    spinner = Thread(target=executor.spin, daemon=True)
    spinner.start()
    node.reader = node_reader = None
    try:
        run = Path(v11.HERE) / "runs" / time.strftime("plan-b_%Y%m%d_%H%M%S")
        run.mkdir(parents=True, exist_ok=True)
        with (run / "mission.csv").open("w", newline="", buffering=1) as output:
            events = csv.writer(output)
            events.writerow(["ros_time", "event", "odom_x", "odom_y", "yaw_deg", "note"])
            robot = Robot(node, cfg, real, events)
            try:
                if real:
                    from servo_check import Reader

                    node_reader = v11.rclpy.create_node("plan_b_servo_read")
                    node.reader = Reader(node_reader, False)
                else:
                    node.create_subscription(v11.JointState, "joint_states", node.on_jaws, 10)
                if record:
                    node.rec = v11.Recorder(node, str(run))
                    node.rec.start()
                end = time.monotonic() + 20.0
                while time.monotonic() < end:
                    if node.odometry and node.cinfo is not None and node.arm_feedback and node.now() > 0:
                        break
                    time.sleep(0.05)
                else:
                    raise Incomplete("ROS startup missing odometry, clock, camera calibration or arm feedback")
                print(f"Logging to {run}", flush=True)
                return 0 if PlanB(robot, cfg).run() else 2
            except (Exception, KeyboardInterrupt, SystemExit) as exc:
                robot.stop()
                reason = "operator interrupted the mission" if isinstance(exc, KeyboardInterrupt) else str(exc)
                robot.mark("INCOMPLETE", reason)
                return 2
    finally:
        node.stop()
        if node.rec is not None:
            node.rec.drain()
        executor.shutdown(timeout_sec=3.0)
        spinner.join(timeout=3.0)
        if node_reader is not None:
            node_reader.destroy_node()
        node.destroy_node()
        if v11.rclpy.ok():
            v11.rclpy.shutdown()

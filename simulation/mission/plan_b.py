#!/usr/bin/env python3
"""Plan B mission policy and clearance geometry, independent of ROS."""
import argparse
import math
from dataclasses import dataclass

FRONT, BACK, HALF_WIDTH = 0.1087, 0.148, 0.0867
TAPE_HALF = 0.012
COW_HALF_LENGTH, COW_HALF_WIDTH = 0.061, 0.025
DEBRIS_GRASP = 0.165


class Incomplete(RuntimeError):
    """The mission stopped without a verified placement."""


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    @property
    def xy(self):
        return self.x, self.y

    def local(self, point):
        x, y = point[0] - self.x, point[1] - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * x + s * y, -s * x + c * y

    def world(self, point):
        x, y = point
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y


@dataclass(frozen=True)
class Target:
    xy: tuple
    length: float
    width: float
    height: float
    yaw: float

    def half_span(self, heading):
        angle = self.yaw - heading
        return (self.length * abs(math.sin(angle)) + self.width * abs(math.cos(angle))) / 2

    def cow_half_span(self, heading):
        angle = self.yaw - heading
        return COW_HALF_LENGTH * abs(math.sin(angle)) + COW_HALF_WIDTH * abs(math.cos(angle))


@dataclass(frozen=True)
class Observation:
    pose: Pose
    cow: Target = None
    debris: tuple = ()
    cow_stamp: float = None


@dataclass(frozen=True)
class Tolerances:
    rescue_distance: float = 0.65
    rescue_lateral: float = 0.05
    rescue_bearing: float = 10.0
    grasp_distance: float = 0.19
    grasp_tolerance: float = 0.016
    grasp_attempts: int = 2
    clearance: float = 0.020
    camera_age: float = 1.5
    floor_age: float = 55.0
    drive_step: float = 0.12
    arrival: float = 0.032
    heading: float = 4.0
    drop_offset: tuple = (-0.18, 0.0)
    drop_half_size: tuple = (0.10, 0.09)
    max_distance: float = 2.5
    max_seconds: float = 900.0


@dataclass(frozen=True)
class Lane:
    center: Pose
    width: float

    def intersects(self, target):
        lateral = self.center.local(target.xy)[1]
        return abs(lateral) <= self.width / 2 + TAPE_HALF + target.half_span(self.center.yaw)

    def base_inside(self, xy, heading, margin):
        angle = heading - self.center.yaw
        width = HALF_WIDTH * abs(math.cos(angle)) + BACK * abs(math.sin(angle))
        return abs(self.center.local(xy)[1]) + width + margin <= self.width / 2 - TAPE_HALF


@dataclass(frozen=True)
class Footprint:
    front: float = FRONT
    half_width: float = HALF_WIDTH
    back: float = BACK

    def contains(self, xy, margin=0):
        x, y = xy
        return -self.back - margin <= x <= self.front + margin and abs(y) <= self.half_width + margin


class Floor:
    """Depth evidence in odometry cells. Occupied cells persist until seen as floor."""
    resolution = 0.015

    def __init__(self):
        self.cells = {}

    def query(self, pose, radius, required, allowed_age, now):
        res = self.resolution
        x0, y0 = self.cell((pose.x - radius, pose.y - radius))
        x1, y1 = self.cell((pose.x + radius, pose.y + radius))
        unknown = False
        for i in range(x0, x1 + 1):
            for j in range(y0, y1 + 1):
                point = pose.local(((i + 0.5) * res, (j + 0.5) * res))
                if not required(point):
                    continue
                sample = self.cells.get((i, j))
                if sample is None:
                    unknown = True
                elif sample[1]:
                    return "blocked"
                elif now - sample[0] > allowed_age:
                    unknown = True
        return "uncertain floor visibility" if unknown else "clear"

    def cell(self, xy):
        return tuple(math.floor(value / self.resolution) for value in xy)

    def drive(self, start, goal, footprint, margin, age, now):
        dx, dy = start.local(goal)
        swept = max(abs(dx), abs(dy)) + max(footprint.front, footprint.back, footprint.half_width) + margin

        def required(point):
            x, y = point
            # Test the added floor at the leading edges. Include the existing
            # safety margin at those edges, where a low object could already sit.
            new_floor = ((dx > 0.003 and x > footprint.front) or (dx < -0.003 and x < -footprint.back)
                         or (dy > 0.003 and y > footprint.half_width) or (dy < -0.003 and y < -footprint.half_width))
            return (new_floor and min(0, dx) - footprint.back - margin <= x <= max(0, dx) + footprint.front + margin
                    and min(0, dy) - footprint.half_width - margin <= y <= max(0, dy) + footprint.half_width + margin)

        return self.query(start, math.sqrt(2) * swept, required, age, now)

    def pickup(self, pose, cow, grasp_distance, margin, age, now):
        x, y = pose.local(cow.xy)
        travel = max(0, x - grasp_distance)
        path = self.drive(pose, pose.world((travel, 0)), Footprint(), margin, age, now)
        if path != "clear":
            return path
        # The floor in front of the cow must also be seen across the jaws' path.
        # End at the near face, where the cow itself occludes the floor.
        near = x - cow.cow_half_span(pose.yaw + math.pi / 2)
        left, right = min(y, 0) - 0.045 - margin, max(y, 0) + 0.045 + margin
        return self.query(pose, x + margin,
                          lambda p: FRONT < p[0] < near and left <= p[1] <= right, age, now)

    def turn(self, pose, footprint, margin, age, now):
        radius = math.hypot(max(footprint.front, footprint.back), footprint.half_width) + margin
        return self.query(pose, radius,
                          lambda p: math.hypot(*p) <= radius and not footprint.contains(p), age, now)


def in_drop_zone(entry, target, cfg):
    return all(abs(value - center) + target.cow_half_span(entry.yaw + axis) <= half
               for value, center, half, axis in zip(entry.local(target.xy), cfg.drop_offset,
                                                     cfg.drop_half_size, (math.pi / 2, 0)))


class PlanB:
    def __init__(self, robot, cfg):
        self.robot = robot
        self.cfg = cfg

    def run(self):
        robot, cfg = self.robot, self.cfg
        try:
            robot.stop()
            entry = robot.pose()
            robot.mark("ENTRY", f"recorded odometry {entry}; drop center {cfg.drop_offset}, half-size {cfg.drop_half_size} m")
            lane = robot.start(entry)
            cow = self.search(entry, lane)
            self.pickup(cow)
            self.return_to_entry(entry)
            robot.place(entry.world(cfg.drop_offset), entry)
            robot.mark("SUCCESS", "cow released and resting inside the entry drop zone")
            return True
        except Incomplete as exc:
            robot.stop()
            robot.mark("INCOMPLETE", str(exc))
            return False
        finally:
            robot.stop()

    def search(self, entry, lane):
        robot, cfg = self.robot, self.cfg
        while True:
            seen = robot.observe()
            pose, cow = seen.pose, seen.cow
            along = entry.local(pose.xy)[0]
            if along >= cfg.max_distance:
                raise Incomplete("outbound distance limit reached before pickup")
            if cow is not None and not lane.intersects(cow):
                cow = None
            cow_x, cow_y = pose.local(cow.xy) if cow else (math.inf, 0)
            # Only present observations nominate debris, ordered along the lane.
            # A block beyond the cow is left for a different mission.
            debris = [block for block in seen.debris if lane.intersects(block)
                      and FRONT < pose.local(block.xy)[0] < cow_x]
            aligned = (FRONT < cow_x <= cfg.rescue_distance and abs(cow_y) <= cfg.rescue_lateral
                       and abs(math.degrees(math.atan2(cow_y, cow_x))) <= cfg.rescue_bearing
                       and abs(math.degrees(wrap(pose.yaw - entry.yaw))) <= cfg.heading)
            if aligned:
                proof = robot.pickup_path(seen, cow)
                if proof == "clear":
                    robot.mark("RESCUE_TRIGGER", f"cow at {cow_x:.3f} m forward, {cow_y:+.3f} m lateral; pickup corridor clear")
                    return cow
                if not debris:
                    raise Incomplete(f"pickup corridor {proof}")
            if debris:
                block = min(debris, key=lambda item: pose.local(item.xy)[0])
                x, y = pose.local(block.xy)
                # Approach in small steps so a newly visible cow or blocker gets a vote.
                if x <= DEBRIS_GRASP + cfg.grasp_tolerance:
                    robot.clear_debris(block, lane)
                else:
                    robot.move(pose.world((min(cfg.drive_step, x - DEBRIS_GRASP), 0)), entry.yaw)
                continue
            if cow_x <= cfg.rescue_distance and not aligned:
                if abs(cow_y) > cfg.grasp_tolerance:
                    goal = pose.world((0, cow_y))
                    if lane.base_inside(goal, entry.yaw, cfg.clearance):
                        robot.move(goal, entry.yaw)
                        continue
                raise Incomplete("cow is outside the pickup alignment limits")
            step = min(cfg.drive_step, cfg.max_distance - along, cow_x - cfg.grasp_distance)
            if step <= cfg.grasp_tolerance:
                raise Incomplete("no verified progress toward the cow")
            robot.move(pose.world((step, 0)), entry.yaw)

    def pickup(self, target):
        robot, cfg = self.robot, self.cfg
        for attempt in range(1, cfg.grasp_attempts + 1):
            robot.stop()
            seen = robot.observe(target.xy)
            while seen.cow is not None and math.dist(seen.cow.xy, target.xy) <= 0.085:
                target = seen.cow
                x, y = seen.pose.local(target.xy)
                if abs(y) > cfg.rescue_lateral or x < cfg.grasp_distance - cfg.grasp_tolerance:
                    break
                proof = robot.pickup_path(seen, target)
                if proof != "clear":
                    raise Incomplete(f"pickup corridor {proof} during approach")
                if x <= cfg.grasp_distance + cfg.grasp_tolerance:
                    if robot.grasp(target):
                        robot.mark("GRASP", f"attempt {attempt}: cow held after lift and in carry pose")
                        return
                    break
                step = min(cfg.drive_step, x - cfg.grasp_distance)
                if x - cfg.grasp_distance <= cfg.drive_step:
                    robot.observe_turn_sides()
                    updated = robot.observe(target.xy)
                    if updated.cow is None or math.dist(updated.cow.xy, target.xy) > 0.018:
                        break
                    target = updated.cow
                robot.move(seen.pose.world((step, 0)), seen.pose.yaw, pickup=target)
                seen = robot.observe(target.xy)
            robot.stop()
            robot.mark("GRASP", f"attempt {attempt}: cow acquisition or hold was not confirmed")
        raise Incomplete(f"could not secure cow in {cfg.grasp_attempts} attempts")

    def return_to_entry(self, entry):
        robot, cfg = self.robot, self.cfg
        reverse = wrap(entry.yaw + math.pi)
        robot.require_hold("before turnaround")
        pose = robot.pose()
        along, lateral = entry.local(pose.xy)
        if abs(lateral) > cfg.arrival / 2:
            robot.move(entry.world((along, 0)), entry.yaw, carry=True)
        robot.turn(reverse)
        robot.require_hold("after turnaround")
        pose = robot.pose()
        if abs(wrap(pose.yaw - reverse)) > math.radians(cfg.heading):
            raise Incomplete("reverse heading unconfirmed after turnaround")
        robot.mark("TURNAROUND", f"reverse heading confirmed at {math.degrees(pose.yaw):.1f} degrees")
        while math.dist(pose.xy, entry.xy) > cfg.arrival:
            robot.require_hold("on return")
            along, lateral = entry.local(pose.xy)
            if along <= 0 or abs(lateral) > cfg.arrival:
                raise Incomplete("return departed the recorded entry axis")
            goal = entry.world((max(0, along - cfg.drive_step), 0))
            robot.move(goal, reverse, carry=True, forward_only=True)
            pose = robot.pose()
        robot.stop()
        robot.require_hold("at entry")
        if abs(wrap(pose.yaw - reverse)) > math.radians(cfg.heading):
            raise Incomplete("arrival heading outside tolerance")
        robot.mark("ARRIVAL", f"stopped {math.dist(pose.xy, entry.xy):.3f} m from the recorded entry")


def parse_args():
    cfg = Tolerances()
    parser = argparse.ArgumentParser(description="Plan B: clear a straight yellow lane and bring the cow to the entry")
    parser.add_argument("--real", action="store_true", help="operate the real LanderPi after the YES prompt")
    parser.add_argument("--no-rec", action="store_true", help="skip RGB-D snapshots; keep the CSV event log")
    for name, kind, help_text in (
        ("rescue_distance", float, "maximum trigger distance, metres"),
        ("rescue_lateral", float, "maximum trigger lateral offset, metres"),
        ("rescue_bearing", float, "maximum trigger bearing, degrees"),
        ("grasp_distance", float, "cow center to base at pickup, metres"),
        ("grasp_tolerance", float, "grasp distance tolerance, metres"),
        ("grasp_attempts", int, "maximum grasp attempts"),
        ("clearance", float, "clearance outside the swept footprint, metres"),
        ("camera_age", float, "maximum synchronized frame age, ROS seconds"),
        ("floor_age", float, "maximum age of supporting floor evidence, ROS seconds"),
        ("drive_step", float, "maximum distance per checked move, metres"),
        ("arrival", float, "maximum entry position error, metres"),
        ("heading", float, "maximum entry/reverse heading error, degrees"),
        ("max_distance", float, "maximum outbound travel from the entry, metres"),
        ("max_seconds", float, "wall-clock mission deadline, seconds"),
    ):
        parser.add_argument("--" + name.replace("_", "-"), type=kind, default=getattr(cfg, name), help=help_text)
    parser.add_argument("--drop-offset", type=float, nargs=2, default=cfg.drop_offset,
                        metavar=("FORWARD", "LEFT"), help="drop center in the starting frame, metres")
    parser.add_argument("--drop-half-size", type=float, nargs=2, default=cfg.drop_half_size,
                        metavar=("FORWARD", "LEFT"), help="drop-zone half dimensions, metres")
    args = vars(parser.parse_args())
    real, record = args.pop("real"), not args.pop("no_rec")
    numbers = [v for k, v in args.items() if k not in ("drop_offset", "drop_half_size")]
    if not all(math.isfinite(v) and v > 0 for v in (*numbers, *args["drop_half_size"])):
        parser.error("tolerances and limits must be finite and positive")
    if not all(math.isfinite(v) for v in args["drop_offset"]):
        parser.error("drop offsets must be finite")
    if not (FRONT + COW_HALF_LENGTH <= args["grasp_distance"] < args["rescue_distance"] <= 1.0
            and args["grasp_tolerance"] <= 0.025 and args["drive_step"] <= 0.18
            and args["heading"] <= 8 and args["clearance"] >= 0.012):
        parser.error("grasp, step, approach, heading or clearance outside the supported range")
    args["drop_offset"] = tuple(args["drop_offset"])
    args["drop_half_size"] = tuple(args["drop_half_size"])
    return real, record, Tolerances(**args)


if __name__ == "__main__":
    import os

    os.environ.setdefault("LANE_COLOR", "yellow")
    options = parse_args()
    from plan_b_ros import launch

    raise SystemExit(launch(*options))

"""Closed-loop geometric simulation for Plan B policy and swept-floor checks.

The plant is idealized. It quantizes visible floor/obstacles in the mission's
grid, applies checked odometry moves and models grasp/release outcomes.
"""
import math
import unittest
from dataclasses import replace

from plan_b import (BACK, FRONT, HALF_WIDTH, Floor, Footprint, Incomplete, Lane,
                    Observation, PlanB, Pose, Target, Tolerances, in_drop_zone)


class Arena:
    def __init__(self, cfg, cow_x, blocks, *, fail_grasp=False, block_return=False, lose_cow=False,
                 hide_floor=False, bad_drop=False):
        self.cfg = cfg
        self.entry = Pose(2.0, -1.0, 0.28)
        self.base = self.entry
        self.cow = self.target(cow_x, 0, 0.119, 0.048, 0.084)
        self.blocks = {name: self.target(x, y, 0.033, 0.030, h) for name, x, y, h in blocks}
        self.events = []
        self.cleared = []
        self.moves = []
        self.fail_grasp = fail_grasp
        self.block_return = block_return
        self.lose_cow = lose_cow
        self.hide_floor = hide_floor
        self.bad_drop = bad_drop
        self.floor = Floor()
        self.seconds = 0
        self.grasp_attempts = 0
        self.held = False
        self.stopped = False

    def target(self, x, y, length, width, height):
        return Target(self.entry.world((x, y)), length, width, height, self.entry.yaw)

    def pose(self):
        return self.base

    def stop(self):
        self.stopped = True

    def mark(self, state, note):
        self.events.append((state, note))

    def start(self, entry):
        assert self.stopped and entry == self.entry and not self.moves
        return Lane(entry, 0.37)

    def observe(self, aim=None):
        self.stop()
        self.refresh()
        cow = self.cow if self.cow and FRONT < self.base.local(self.cow.xy)[0] < 1.35 else None
        debris = tuple(block for block in self.blocks.values() if FRONT < self.base.local(block.xy)[0] < 1.0)
        return Observation(self.base, cow, debris)

    def refresh(self):
        self.seconds += 1
        rad = self.floor.resolution
        low = self.floor.cell((self.base.x - 0.85, self.base.y - 0.85))
        high = self.floor.cell((self.base.x + 0.85, self.base.y + 0.85))
        obstacles = [(Pose(*obj.xy, obj.yaw), obj.length / 2, obj.width / 2)
                     for obj in (*self.blocks.values(), self.cow) if obj]
        for i in range(low[0], high[0] + 1):
            for j in range(low[1], high[1] + 1):
                xy = ((i + 0.5) * rad, (j + 0.5) * rad)
                bx, by = self.base.local(xy)
                if self.hide_floor and FRONT < bx < 0.4 and abs(by) < 0.12:
                    continue
                is_occupied = any(abs(x) <= length and abs(y) <= width
                                  for box, length, width in obstacles for x, y in [box.local(xy)])
                self.floor.cells[i, j] = self.seconds, is_occupied

    def pickup_path(self, seen, cow):
        return self.floor.pickup(seen.pose, cow, self.cfg.grasp_distance, self.cfg.clearance,
                                 self.cfg.floor_age, self.seconds)

    def move(self, goal, yaw, *, carry=False, forward_only=False, pickup=None):
        self.refresh()
        required = [Footprint()]
        if carry:
            required.append(Footprint(0.21, 0.1, BACK))
        for footprint in required:
            proof = self.floor.drive(self.base, goal, footprint, self.cfg.clearance,
                                     self.cfg.floor_age, self.seconds)
            if proof != "clear":
                raise Incomplete(f"{'return' if carry else 'outbound'} path {proof}")
        if forward_only:
            assert self.base.local(goal)[0] > 0 and self.held
        self.stopped = False
        self.moves.append((self.base, goal, carry, forward_only))
        self.base = Pose(*goal, yaw)
        self.stop()

    def clear_debris(self, target, lane):
        self.stop()
        name = next(name for name, block in self.blocks.items() if block is target)
        along, _ = self.entry.local(target.xy)
        self.blocks[name] = replace(target, xy=self.entry.world((along, 0.29)))
        assert not lane.intersects(self.blocks[name])
        self.cleared.append(name)
        self.mark("DEBRIS_PLACED", name)

    def observe_turn_sides(self):
        assert self.stopped
        self.refresh()

    def grasp(self, target):
        assert self.stopped and self.cow is not None
        x, _ = self.base.local(target.xy)
        assert abs(x - self.cfg.grasp_distance) <= self.cfg.grasp_tolerance
        self.grasp_attempts += 1
        if self.fail_grasp:
            return False
        self.held, self.cow = True, None
        return True

    def require_hold(self, phase):
        if not self.held:
            raise Incomplete(f"cow lost {phase}")

    def turn(self, yaw):
        assert self.stopped and self.held
        self.refresh()
        proof = self.floor.turn(self.base, Footprint(0.21, 0.1, BACK), self.cfg.clearance,
                                self.cfg.floor_age, self.seconds)
        if proof != "clear":
            raise Incomplete(f"turnaround {proof}")
        self.base = Pose(*self.base.xy, yaw)
        if self.block_return:
            x, y = self.entry.local(self.base.world((0.26, 0.0)))
            self.blocks["return blocker"] = self.target(x, y, 0.05, 0.07, 0.012)
        if self.lose_cow:
            self.held = False

    def place(self, goal, entry):
        assert self.stopped and self.held
        self.held = False
        if self.bad_drop:
            goal = self.entry.world((-0.30, 0.0))
        released = Target(goal, 0.119, 0.048, 0.084, entry.yaw)
        self.cow = released
        if not in_drop_zone(entry, released, self.cfg):
            raise Incomplete("release outside the entry drop zone")
        self.mark("PLACEMENT", "cow resting at entry")


class RescueScenarios(unittest.TestCase):
    cfg = Tolerances()

    def assert_success(self, arena, cleared):
        self.assertTrue(PlanB(arena, self.cfg).run(), arena.events)
        self.assertEqual(arena.cleared, cleared)
        self.assertTrue(arena.stopped)
        self.assertFalse(arena.held)
        self.assertTrue(in_drop_zone(arena.entry, arena.cow, self.cfg))
        states = [state for state, _ in arena.events if state != "DEBRIS_PLACED"]
        self.assertEqual(states, ["ENTRY", "RESCUE_TRIGGER", "GRASP", "TURNAROUND", "ARRIVAL", "PLACEMENT", "SUCCESS"])
        self.assertTrue(any(carry and forward for _, _, carry, forward in arena.moves))

    def assert_incomplete(self, arena, reason):
        self.assertFalse(PlanB(arena, self.cfg).run(), arena.events)
        self.assertTrue(arena.stopped)
        self.assertEqual(arena.events[-1][0], "INCOMPLETE")
        self.assertIn(reason, arena.events[-1][1])
        self.assertNotIn("SUCCESS", [state for state, _ in arena.events])

    def test_far_cow_behind_three_blocks(self):
        arena = Arena(self.cfg, 1.68, [("a", .49, 0, .03), ("b", .88, 0, .03), ("c", 1.24, 0, .03)])
        self.assert_success(arena, ["a", "b", "c"])

    def test_midway_cow_leaves_debris_beyond_it(self):
        arena = Arena(self.cfg, 1.03, [("a", .43, 0, .03), ("b", .64, 0, .03), ("beyond", 1.42, 0, .03)])
        beyond = arena.blocks["beyond"]
        self.assert_success(arena, ["a", "b"])
        self.assertEqual(arena.blocks["beyond"], beyond)
        states = [state for state, _ in arena.events]
        self.assertEqual(states[states.index("RESCUE_TRIGGER") - 1], "DEBRIS_PLACED")

    def test_clear_approach_triggers_before_first_move(self):
        arena = Arena(self.cfg, 0.64, [])
        self.assert_success(arena, [])
        self.assertEqual(arena.events[1][0], "RESCUE_TRIGGER")

    def test_failed_grasp_is_bounded(self):
        arena = Arena(self.cfg, .64, [], fail_grasp=True)
        self.assert_incomplete(arena, "could not secure cow")
        self.assertEqual(arena.grasp_attempts, self.cfg.grasp_attempts)
        self.assertFalse(any(carry for _, _, carry, _ in arena.moves))

    def test_low_blocker_after_turn_stops_return(self):
        arena = Arena(self.cfg, .64, [], block_return=True)
        self.assert_incomplete(arena, "return path blocked")
        self.assertTrue(arena.held)
        self.assertFalse(any(carry for _, _, carry, _ in arena.moves))

    def test_low_debris_in_front_of_cow_is_cleared_first(self):
        arena = Arena(self.cfg, .64, [("shim", .35, 0, .012)])
        self.assert_success(arena, ["shim"])
        self.assertEqual(arena.events[1], ("DEBRIS_PLACED", "shim"))

    def test_unknown_floor_stops_prior_to_rescue_or_motion(self):
        arena = Arena(self.cfg, .64, [], hide_floor=True)
        self.assert_incomplete(arena, "uncertain floor visibility")
        self.assertFalse(arena.moves)

    def test_lost_cow_stops_before_return(self):
        arena = Arena(self.cfg, .64, [], lose_cow=True)
        self.assert_incomplete(arena, "cow lost")
        self.assertFalse(any(carry for _, _, carry, _ in arena.moves))

    def test_out_of_zone_drop_cannot_report_success(self):
        arena = Arena(self.cfg, .64, [], bad_drop=True)
        self.assert_incomplete(arena, "outside the entry drop zone")

    def test_stale_floor_is_unknown(self):
        floor = Floor()
        pose = Pose(0, 0, 0)
        floor.cells[10, 0] = (0, False)
        self.assertEqual(floor.query(pose, 0.2, lambda xy: math.dist(xy, (0.1575, 0.0075)) < 0.001, 1, 3),
                         "uncertain floor visibility")


if __name__ == "__main__":
    unittest.main()

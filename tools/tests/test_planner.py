"""Tests for the planner's logic (planner_core.py) -- no window, no robot.

Run from the repository root:   python -m unittest discover tools/tests
"""
import copy
import math
import os
import sys
import tempfile
import unittest
from unittest.mock import mock_open, patch

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import planner_core as pc  # noqa: E402

# The tests describe the default robot (claw pin sensor fitted), whatever this computer's
# robot_settings.json says: PLAN_CTX is loaded from that file when planner_core is imported.
pc.PLAN_CTX["pinSensor"] = True

B = pc.new_block
START = (-48.0, -60.0, 0.0)


class RobotDimensions(unittest.TestCase):
    def test_reads_width_and_length_in_footprint_order(self):
        source = "constexpr double ROBOT_WIDTH = 13.25;\nconstexpr float ROBOT_LENGTH = 17.25f;"
        with patch("builtins.open", mock_open(read_data=source)):
            self.assertEqual(pc.RobotSpec.fromMainCpp().size, (17.25, 13.25))

    def test_falls_back_only_for_the_invalid_dimension(self):
        source = "constexpr double ROBOT_WIDTH = 13.25;\nconstexpr double ROBOT_LENGTH = 0;"
        with patch("builtins.open", mock_open(read_data=source)):
            self.assertEqual(pc.RobotSpec.fromMainCpp().size, (pc.DEFAULT_ROBOT_IN, 13.25))


def route():
    return [B("moveToPoint", x=-48, y=-40), B("waitUntilDone"),
            B("turnToHeading", theta=90, direction="CW"), B("waitUntilDone"),
            B("swingToHeading", theta=-45, side="LEFT"), B("waitUntilDone"),
            B("moveToPose", x=-20, y=0, theta=30), B("waitUntilDone"),
            B("goToPin", x=-24, y=-24), B("waitUntilDone")]


class Simulation(unittest.TestCase):
    def test_drives_to_its_target(self):
        end = pc.simulate([B("moveToPoint", x=-48, y=-30)], START)[0][0]
        self.assertAlmostEqual(end[0], -48, delta=1.0)
        self.assertAlmostEqual(end[1], -30, delta=1.0)

    def test_every_block_gets_a_result(self):
        self.assertEqual(len(pc.simulate(route(), START)), len(route()))

    def test_estimate_is_positive_and_splits(self):
        total, driving, other = pc.estimate_seconds(route(), START)
        self.assertGreater(total, 0)
        self.assertAlmostEqual(total, driving + other)


class Flip(unittest.TestCase):
    def ends(self, blocks, start):
        return [p for p, _shape in pc.simulate(blocks, tuple(start))]

    def test_rotate_matches_the_transformed_original(self):
        blocks = route() + [B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT")]
        fb, fs = pc.flip_plan(blocks, START, "rotate")
        for a, b in zip(self.ends(blocks, START), self.ends(fb, fs)):
            self.assertAlmostEqual(b[0], -a[0], delta=0.05)
            self.assertAlmostEqual(b[1], -a[1], delta=0.05)

    def test_mirror_matches_the_transformed_original(self):
        blocks = route()
        fb, fs = pc.flip_plan(blocks, START, "mirror")
        for a, b in zip(self.ends(blocks, START), self.ends(fb, fs)):
            self.assertAlmostEqual(b[0], -a[0], delta=0.05)
            self.assertAlmostEqual(b[1], a[1], delta=0.05)

    def test_flipping_twice_gives_the_original(self):
        for mode in ("rotate", "mirror"):
            fb, fs = pc.flip_plan(route(), START, mode)
            bb, _bs = pc.flip_plan(fb, fs, mode)
            for a, b in zip(route(), bb):
                for key in ("x", "y", "theta", "direction", "side"):
                    if key in a:
                        if isinstance(a[key], float):
                            self.assertAlmostEqual(a[key], b[key], places=1, msg=f"{mode} {key}")
                        else:
                            self.assertEqual(a[key], b[key], f"{mode} {key}")

    def test_mirror_swaps_turn_direction_and_swing_side(self):
        fb, _ = pc.flip_plan([B("turnToHeading", theta=90, direction="CW"),
                              B("swingToHeading", theta=10, side="LEFT")], START, "mirror")
        self.assertEqual((fb[0]["direction"], fb[1]["side"]), ("CCW", "RIGHT"))

    def test_rotate_keeps_direction_but_flips_goal_side(self):
        fb, _ = pc.flip_plan([B("turnToHeading", theta=90, direction="CW"),
                              B("shootAtGoal", x=-24, y=-48, goalSide="TOP")], START, "rotate")
        self.assertEqual(fb[0]["direction"], "CW")
        self.assertEqual(fb[1]["goalSide"], "BOTTOM")

    def test_rotate_lands_goals_and_pins_on_goals_and_pins(self):
        blocks = [B("goToPin", x=p[0], y=p[1]) for p in pc.PINS] + \
                 [B("shootAtGoal", x=g[0], y=g[1]) for g in pc.GOALS]
        fb, _ = pc.flip_plan(blocks, START, "rotate")
        self.assertEqual(pc.flip_report(fb), [])


class Warnings(unittest.TestCase):
    def test_clean_plan(self):
        self.assertEqual(pc.plan_warnings([B("moveToPoint", x=-48, y=-40)], START), [])

    def test_leaving_the_field(self):
        w = pc.plan_warnings([B("moveToPoint", x=90, y=-40)], START)
        self.assertTrue(any("outside the field" in t for t in w))

    def test_driving_through_a_goal(self):
        w = pc.plan_warnings([B("moveToPoint", x=0, y=-20), B("moveToPoint", x=0, y=20)], START)
        self.assertTrue(any("goal" in t for t in w))

    def test_too_long_for_autonomous(self):
        w = pc.plan_warnings([B("wait", ms=16000), B("wait", ms=16000)], START)
        self.assertTrue(any("autonomous" in t for t in w))

    def test_empty_plan(self):
        self.assertEqual(pc.plan_warnings([], START), [])


class Avoiding(unittest.TestCase):
    def test_goes_round_the_goal_in_the_way(self):
        way = pc.avoid_route((0, -30), (0, 30), (15, 15))
        self.assertTrue(way)
        pts = [(0, -30)] + way + [(0, 30)]
        for p, q in zip(pts, pts[1:]):
            self.assertGreater(pc._swept_gap(p, q, (0, 0), 15, 15), pc.GOAL_R)

    def test_clear_way_needs_no_detour(self):
        self.assertEqual(pc.avoid_route((-60, -60), (-60, -30), (15, 15)), [])


class Shooting(unittest.TestCase):
    def test_shoot_expands_to_blocks_ending_in_a_shot(self):
        flat, spans = pc.expand_plan([B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT")], START)
        self.assertEqual(flat[-1]["kind"], "shootToGoal")
        self.assertEqual(spans, [(0, len(flat))])
        self.assertNotIn("shootAtGoal", [b["kind"] for b in flat])

    def test_a_pin_shot_goes_to_level1_and_only_then_turns_the_claw_on(self):
        for chosen in ("CURRENT", pc.LIFT_LEVELS[3]):
            flat, _ = pc.expand_plan([B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT",
                                        isPin="YES", shootLevel=chosen)], START)
            lift, claw = flat[-2:]
            self.assertEqual((lift["kind"], lift["level"], lift["waitLift"]),
                             ("liftToLevel", "Level1", "YES"), chosen)
            self.assertEqual((claw["kind"], claw["clawState"]), ("claw", "ON"))
            self.assertEqual(sum(b["kind"] == "claw" for b in flat), 1)

    def test_other_shots_keep_their_own_level(self):
        flat, _ = pc.expand_plan([B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT",
                                    shootLevel=pc.LIFT_LEVELS[3])], START)
        self.assertEqual([b["level"] for b in flat if b["kind"] == "liftToLevel"],
                         [pc.LIFT_LEVELS[3]])

    def test_hiding_never_changes_what_runs_or_is_saved(self):
        blocks = [B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT"), B("moveToPoint", x=-40, y=-40),
                  B("waitUntilDone")]
        hidden = [dict(b, viewHidden=True) for b in blocks]
        a, b = pc.expand_plan(blocks, START)[0], pc.expand_plan(hidden, START)[0]
        self.assertEqual([pc.block_code(x) for x in a], [pc.block_code(x) for x in b])
        self.assertEqual([pc.block_to_plan_add(x) for x in a],
                         [pc.block_to_plan_add(x) for x in b])
        self.assertEqual(pc.estimate_seconds(a, START), pc.estimate_seconds(b, START))
        self.assertNotIn("viewHidden", b[0]["_shoot"])
        self.assertFalse(any("viewHidden" in x for x in
                             pc.make_section(hidden, START, 0, 2)["blocks"]))

    def test_a_pin_shot_lifts_and_turns_the_claw_on(self):
        flat, _ = pc.expand_plan([B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT",
                                    isPin="YES")], START)
        kinds = {b["kind"] for b in flat if b["kind"] not in pc.MOTIONS}
        self.assertTrue({"liftToLevel", "claw"} <= kinds)
        self.assertNotIn("shootToGoal", kinds)
        self.assertEqual((flat[-1]["kind"], flat[-1]["clawState"]), ("claw", "ON"))


class RouteSafety(unittest.TestCase):
    CTX = dict(pc.PLAN_CTX, size=(17.25, 13.25), front=8.625, back=8.625, avoid=True, auto=True,
               claw="FRONT", exit=6.0, pinSensor=True)

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)

    def test_body_hits_measures_walls_and_goals_by_the_outline(self):
        self.assertAlmostEqual(pc.body_hits([(0, -66, 270)], 8, 8, 14)[0], 1.0)      # sideways
        self.assertAlmostEqual(pc.body_hits([(0, -66, 180)], 8, 8, 14)[0], 2.0)      # nose on
        self.assertEqual(pc.body_hits([(0, -40, 0)], 8, 8, 14), (0.0, {}))
        _wall, into = pc.body_hits([(-24, -38.0, 180)], 8, 8, 14)
        self.assertAlmostEqual(into[(-24, -48)], pc.GOAL_R - 2.0)
        self.assertEqual(pc.body_hits([(-24, -38, 180)], 8, 8, 14, skip=((-24, -48),))[1], {})

    def test_the_approach_point_leaves_room_to_turn_by_a_wall(self):
        size = (17.25, 13.25)
        half = math.hypot(*size) / 2
        clr = pc.goal_clearance(*size)
        for gx, gy, _c in pc.GOALS:
            for side, (dx, dy) in pc.SIDE_DIR.items():
                pre, _stand = pc.shoot_points((gx, gy), side, 4.3, clr)
                self.assertLessEqual(max(abs(pre[0]), abs(pre[1])), 72 - half, (gx, gy, side))
                self.assertGreaterEqual(math.dist(pre, (gx, gy)), half + pc.GOAL_R,
                                        (gx, gy, side))

    def test_an_open_side_keeps_its_usual_approach_point(self):
        clr = pc.goal_clearance(17.25, 13.25)
        pre, _stand = pc.shoot_points((-24, -48), "RIGHT", 4.3, clr)
        self.assertAlmostEqual(math.dist(pre, (-24, -48)), clr + 2.0)

    def test_when_pins_leave_no_way_it_still_goes_round_the_goals(self):
        size = (17.25, 13.25)
        a, b = (-40.0, 48.0), (60.0, 48.0)      # the goal at (24, 48) is on the straight way
        wall_of_pins = [(0.0, y) for y in range(-72, 73, 6)]    # nothing gets through this
        path = pc.plan_route(a, b, size, goals=True, pins=wall_of_pins)
        self.assertEqual(path, pc.plan_route(a, b, size, goals=True))
        self.assertTrue(path, "it must not fall back to driving straight through the goal")

    def spin_is_clear(self, spot, goal, size):
        poses = [(spot[0], spot[1], th) for th in range(0, 360, 2)]
        wall, into = pc.body_hits(poses, size[0] / 2, size[0] / 2, size[1])
        return wall == 0.0 and goal not in into

    def test_the_robot_can_spin_right_round_at_every_approach_point(self):
        size = (17.25, 13.25)
        clr = pc.goal_clearance(*size)
        for gx, gy, _c in pc.GOALS:
            for side in pc.SIDE_DIR:
                for toward in ((0.0, 0.0), (60.0, 60.0), (-60.0, -60.0)):
                    pre, _stand = pc.shoot_points((gx, gy), side, 4.3, clr, toward)
                    self.assertTrue(self.spin_is_clear(pre, (gx, gy), size), (gx, gy, side, pre))

    def test_it_still_drives_straight_at_the_goals_centre(self):
        clr = pc.goal_clearance(17.25, 13.25)
        for gx, gy, _c in pc.GOALS:
            for side in pc.SIDE_DIR:
                pre, stand = pc.shoot_points((gx, gy), side, 4.3, clr, (0.0, 0.0))
                self.assertAlmostEqual(math.dist(stand, (gx, gy)), 4.3, places=6)
                self.assertAlmostEqual(pc.angle_err(pc.heading_to(*pre, gx, gy),
                                                    pc.heading_to(*pre, *stand)), 0, places=4)

    def test_only_a_side_too_close_to_a_wall_is_angled_and_not_by_much(self):
        clr = pc.goal_clearance(17.25, 13.25)
        angled = {}
        for gx, gy, _c in pc.GOALS:
            for side, (dx, dy) in pc.SIDE_DIR.items():
                angle = pc.approach_angle((gx, gy), side, clr)[0]
                if angle:
                    angled[(gx, gy, side)] = angle
                    self.assertEqual(gx * dx + gy * dy, 48, "only sides facing a near wall")
        self.assertEqual(len(angled), 8)
        self.assertLess(max(angled.values()), 30)
        self.assertEqual(pc.approach_angle((-24, -48), "RIGHT", clr)[0], 0.0)

    def test_a_smaller_robot_needs_no_angle(self):
        clr = pc.goal_clearance(15.0, 12.0)
        self.assertEqual(pc.approach_angle((-24, -48), "BOTTOM", clr)[0], 0.0)

    def test_the_angle_leans_to_the_side_the_robot_comes_from(self):
        clr = pc.goal_clearance(17.25, 13.25)
        for from_x, sign in ((-60.0, -1), (10.0, 1)):
            pre, _s = pc.shoot_points((-24, -48), "BOTTOM", 4.3, clr, (from_x, -60.0))
            self.assertEqual(math.copysign(1, pre[0] + 24), sign)

    def test_shots_on_the_sides_facing_a_wall_hit_nothing(self):
        clr = pc.goal_clearance(17.25, 13.25)
        bad = []
        for gx, gy, _c in pc.GOALS:
            for side in pc.SIDE_DIR:
                if not pc.approach_angle((gx, gy), side, clr)[0]:
                    continue
                for smooth in (False, True):
                    for claw in ("FRONT", "BACK"):
                        block = B("shootAtGoal", x=gx, y=gy, goalSide=side, smoothMotion=smooth)
                        bad += [(gx, gy, side, claw, smooth, h[1], round(h[2], 2)) for h in
                                pc.route_hazards([block], (0.0, -24.0, 0.0),   # room to spin there
                                                 dict(self.CTX, claw=claw))]
        self.assertEqual(bad, [])

    def test_a_route_along_a_wall_keeps_the_whole_robot_on_the_field(self):
        size = (17.25, 13.25)
        for a, b in (((-0.1, -57.5), (-50.9, -60.3)), ((-60.0, 40.0), (-58.0, -40.0)),
                     ((50.0, 58.0), (-50.0, 58.0))):
            path = pc.plan_route(a, b, size)
            points = [a, *path, b]
            for p, q in zip(points[1:], points[2:]):
                heading = math.atan2(q[0] - p[0], q[1] - p[1])
                self.assertLessEqual(pc._over_wall(p[0], p[1], heading, size), 0.3, (a, b, path))

    def test_shots_from_clean_starts_hit_nothing(self):
        starts = ((-48.0, -60.0, 0.0), (0.0, -58.0, 270.0), (36.0, 12.0, 90.0),
                  (-12.0, 24.0, 180.0), (58.0, 0.0, 0.0))
        shots = (((-24, -48), "LEFT"), ((-48, 24), "BOTTOM"), ((24, -48), "TOP"),
                 ((-24, 48), "RIGHT"))
        bad = []
        for start in starts:
            for (gx, gy), side in shots:
                block = B("shootAtGoal", x=gx, y=gy, goalSide=side)
                bad += [(start, (gx, gy), side, h[1], round(h[2], 1))
                        for h in pc.route_hazards([block], start, self.CTX)]
        self.assertEqual(bad, [])

    def test_the_users_matchload_stays_off_the_bottom_wall(self):
        block = B("goToMatchload", x=-69.5, y=-60.3, goalX=-24, goalY=-48, goalSide="LEFT")
        hazards = pc.route_hazards([block], (-0.1, -57.5, 0.0), self.CTX)
        self.assertEqual([h for h in hazards if h[1] == "wall"], [])

    def test_a_hand_made_move_into_a_wall_or_goal_is_warned_about(self):
        wall = pc.plan_warnings([B("moveToPoint", x=0, y=-68)], (0.0, -40.0, 180.0))
        self.assertTrue(any("past a wall" in w for w in wall), wall)
        goal = pc.plan_warnings([B("moveToPoint", x=-24, y=-48)], (-24.0, -20.0, 180.0))
        self.assertTrue(any("into the goal at (-24, -48)" in w for w in goal), goal)

    def test_what_it_already_touches_at_the_start_is_not_blamed_on_a_block(self):
        self.assertEqual(pc.route_hazards([B("wait")], (0.0, -70.0, 90.0), self.CTX), [])


class Cycles(unittest.TestCase):
    CTX = RouteSafety.CTX
    START = (0.1, -58.1, 0.0)

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)

    def block(self, **kw):
        return B("goToMatchload", **dict({"x": -70.1, "y": -60.0, "goalX": -24, "goalY": -48,
                                          "goalSide": "LEFT"}, **kw))

    def seq(self, then=None, **kw):
        return pc.matchload_blocks(self.block(**kw), self.START, self.CTX, then)

    def count(self, seq, kind):
        return sum(b["kind"] == kind for b in seq)

    def test_one_cycle_is_the_default_and_what_older_plans_get(self):
        self.assertEqual(self.block()["cycles"], 1)
        old = self.block()
        del old["cycles"]
        self.assertEqual(pc.matchload_blocks(old, self.START, self.CTX), self.seq())

    def test_each_cycle_picks_up_and_scores_with_the_lift_lowered_in_between(self):
        for n in (2, 3):
            seq = self.seq(cycles=n)
            self.assertEqual((self.count(seq, "pinPickup"), self.count(seq, "shootToGoal"),
                              self.count(seq, "homeLift")), (n, n, n - 1))
            order = [b["kind"] for b in seq
                     if b["kind"] in ("pinPickup", "shootToGoal", "homeLift")]
            self.assertEqual(order, ["pinPickup", "shootToGoal", "homeLift"] * (n - 1)
                             + ["pinPickup", "shootToGoal"])

    def test_it_backs_off_the_goal_before_lowering_the_lift(self):
        seq = self.seq(cycles=2)
        shot = next(i for i, b in enumerate(seq) if b["kind"] == "shootToGoal")
        self.assertEqual([b["kind"] for b in seq[shot + 1:shot + 4]],
                         ["moveToPoint", "waitUntilDone", "homeLift"])

    def test_what_follows_the_block_still_applies_after_the_last_cycle(self):
        self.assertEqual(self.seq(cycles=2)[-1]["kind"], "shootToGoal")
        self.assertEqual(self.seq("matchload", cycles=2)[-1]["kind"], "homeLift")
        self.assertEqual(self.seq("move", cycles=2)[-1]["kind"], "waitUntilDone")

    def test_two_cycles_are_the_same_as_two_blocks(self):
        two = [self.block(), self.block()]
        flat_two, _s = pc.expand_plan(two, self.START)
        flat_loop, _s = pc.expand_plan([self.block(cycles=2)], self.START)
        strip = lambda flat: [pc.block_code(b) for b in flat]
        self.assertEqual(strip(flat_loop), strip(flat_two))

    def test_every_cycle_arrives_at_the_matchload_and_the_goal(self):
        seq = self.seq(cycles=3)
        sim = pc.simulate(seq, self.START)
        sx, sy, square, _into = pc.matchload_pose(self.block(), self.CTX)
        for i, b in enumerate(seq):
            x, y, th = sim[i][0]
            if b["kind"] == "pinPickup":
                self.assertLess(math.hypot(x - sx, y - sy), 2.0, i)
                self.assertLess(abs(pc.angle_err(square, th)), 8.0, i)
            if b["kind"] == "shootToGoal":
                self.assertLess(abs(pc.angle_err(pc.heading_to(x, y, -24, -48), th)), 3.0, i)

    def test_hits_nothing_over_three_cycles(self):
        hazards = pc.route_hazards([self.block(cycles=3)], self.START, self.CTX)
        self.assertEqual(hazards, [])

    def test_the_count_is_kept_sensible(self):
        for given, used in ((0, 1), (-4, 1), (1, 1), (7, 7), (999, 10), ("x", 1), (None, 1)):
            self.assertEqual(pc.cycle_count({"cycles": given}), used, given)

    def test_it_saves_and_reads_back_as_one_block(self):
        block = self.block(cycles=3)
        flat, _spans = pc.expand_plan([block], self.START)
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, self.START, cpp, hpp)
            self.assertEqual(pc.read_auto_function("t", cpp)[1:], ([block], []))
            with open(cpp) as f:
                self.assertEqual(f.read().count("pinPickup("), 3)

    def test_warns_about_time_an_arm_combo_no_backing_off_and_too_many_steps(self):
        warn = lambda **kw: " | ".join(pc.plan_warnings([self.block(**kw)], self.START))
        self.assertIn("autonomous period", warn(cycles=5))
        with patch.object(pc, "COMBO_LEVELS", {self.block()["level"]}):
            self.assertIn("arm combo", warn(cycles=2))
            self.assertNotIn("arm combo", warn(cycles=1))
        self.assertIn("back off after is 0", warn(cycles=2, backOffIn=0))
        with patch.object(pc, "ROBOT_MAX_STEPS", 20):
            self.assertIn("use fewer cycles", warn(cycles=2))

    def test_the_planners_step_limit_matches_the_robots(self):
        with open(os.path.join(pc.HERE, "..", "src", "laptop_plan.cpp"), encoding="utf-8") as f:
            self.assertIn(f"kMaxSteps = {pc.ROBOT_MAX_STEPS};", f.read())


class CycleLevels(unittest.TestCase):
    CTX = RouteSafety.CTX
    START = (0.1, -58.1, 0.0)

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)
        self.one, self.two, self.three, self.four = pc.LIFT_LEVELS[:4]

    def block(self, **kw):
        return B("goToMatchload", **dict({"x": -70.1, "y": -60.0, "goalX": -24, "goalY": -48,
                                          "goalSide": "LEFT", "level": self.two}, **kw))

    def lifted(self, block):
        """The level of each lift the plan sends, in order."""
        seq = pc.matchload_blocks(block, self.START, self.CTX)
        return [b["level"] for b in seq if b["kind"] == "liftToLevel"]

    def test_a_cycle_never_set_scores_where_the_first_does(self):
        block = self.block(cycles=3)
        self.assertEqual([pc.cycle_level(block, n) for n in range(3)], [self.two] * 3)
        self.assertEqual(self.lifted(block), [self.two] * 3)

    def test_each_cycle_lifts_to_its_own_level_in_order(self):
        block = self.block(cycles=3, cycleLevels=[self.three, self.four])
        self.assertEqual(self.lifted(block), [self.two, self.three, self.four])
        waited = dict(block, waitLift="YES")
        self.assertEqual(self.lifted(waited), [self.two, self.three, self.four])

    def test_setting_one_cycle_leaves_the_others_alone(self):
        block = self.block(cycles=4)
        block.update(pc.with_cycle_level(block, 2, self.four))
        self.assertEqual([pc.cycle_level(block, n) for n in range(4)],
                         [self.two, self.two, self.four, self.two])
        block.update(pc.with_cycle_level(block, 0, self.one))
        self.assertEqual([pc.cycle_level(block, n) for n in range(4)],
                         [self.one, self.two, self.four, self.two])

    def test_fewer_cycles_then_more_again_remembers_the_levels(self):
        block = self.block(cycles=3, cycleLevels=[self.three, self.four])
        block["cycles"] = 1
        self.assertEqual(self.lifted(block), [self.two])
        block.update(pc.with_cycle_level(block, 0, self.one))
        block["cycles"] = 3
        self.assertEqual(self.lifted(block), [self.one, self.three, self.four])

    def test_the_list_row_shows_levels_only_when_they_differ(self):
        same = pc.block_summary(self.block(cycles=3))
        self.assertEqual(same.count(self.two), 1)
        mixed = pc.block_summary(self.block(cycles=3, cycleLevels=[self.three, self.four]))
        self.assertIn(f"{self.two}>{self.three}>{self.four}", mixed)

    def test_warnings_name_the_cycle_whose_level_is_the_trouble(self):
        with patch.object(pc, "DROP_LEVELS", [self.two, self.three]), \
                patch.object(pc, "COMBO_LEVELS", {self.three}):
            said = " | ".join(pc.plan_warnings(
                [self.block(cycles=3, cycleLevels=[self.three, self.one])], self.START))
            self.assertIn(f"cycle 3): {self.one} has no drop position", said)
            self.assertIn(f"cycle 2 ({self.three}) runs an arm combo", said)
            last_only = " | ".join(pc.plan_warnings(
                [self.block(cycles=2, cycleLevels=[self.three])], self.START))
            self.assertNotIn("arm combo", last_only, "nothing is picked up after the last")

    def test_saves_reads_back_and_a_section_with_a_bad_level_is_refused(self):
        block = self.block(cycles=3, cycleLevels=[self.three, self.four])
        flat, _spans = pc.expand_plan([block], self.START)
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, self.START, cpp, hpp)
            self.assertEqual(pc.read_auto_function("t", cpp)[1], [block])
            with open(cpp) as f:
                code = f.read()
            for index in (1, 2, 3):
                self.assertIn(f"liftRunLevel({index}, false", code)
            with patch.object(pc, "SECTIONS_DIR", tmp):
                pc.save_section("s", {"entry": [0, 0, 0], "blocks": [block]})
                self.assertEqual(pc.load_section("s")["blocks"], [block])
                pc.save_section("s", {"entry": [0, 0, 0],
                                      "blocks": [dict(block, cycleLevels=["Level99"])]})
                with self.assertRaises(ValueError):
                    pc.load_section("s")


class CycleSpeedsAndAsyncHome(unittest.TestCase):
    CTX = RouteSafety.CTX
    START = (0.1, -58.1, 0.0)

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)

    def block(self, **kw):
        return B("goToMatchload", **dict({"x": -70.1, "y": -60.0, "goalX": -24, "goalY": -48,
                                          "goalSide": "LEFT"}, **kw))

    def seq(self, **kw):
        return pc.matchload_blocks(self.block(**kw), self.START, self.CTX)

    def trips(self, seq):
        """The moves of each trip, in order: (to the loader, to the goal) per cycle."""
        out, current = [], []
        for b in seq:
            if b["kind"] in ("pinPickup", "shootToGoal"):
                out.append(current)
                current = []
            elif "maxSpeed" in b:
                current.append(b)
        return out

    def test_full_speed_and_a_waited_for_homing_by_default(self):
        block = self.block()
        self.assertEqual((block["matchSpeed"], block["goalSpeed"], block["homeAsync"]),
                         (127, 127, False))
        old = self.block(cycles=2)
        del old["matchSpeed"], old["homeAsync"]
        self.assertEqual(pc.matchload_blocks(old, self.START, self.CTX), self.seq(cycles=2))
        self.assertEqual([b["waitLift"] for b in self.seq(cycles=2) if b["kind"] == "homeLift"],
                         ["YES"])

    def test_each_cycle_keeps_to_its_own_two_speeds_each_way(self):
        for pins in (False, True):
            seq = self.seq(cycles=3, avoidPins=pins, matchSpeed=90, cycleMatchSpeeds=[50, 70],
                           goalSpeed=80, cycleGoalSpeeds=[40, 60], minSpeed=20)
            trips = self.trips(seq)
            self.assertEqual(len(trips), 6)
            for number, (to_loader, to_goal) in enumerate(zip(trips[::2], trips[1::2])):
                for part, cap in ((to_loader, (90, 50, 70)[number]),
                                  (to_goal, (80, 40, 60)[number])):
                    self.assertTrue(part)
                    for b in part:
                        self.assertLessEqual(b["maxSpeed"], cap, (pins, number, b))
                        self.assertLessEqual(b["minSpeed"], b["maxSpeed"])

    def test_backing_off_the_goal_uses_the_next_cycles_speed_to_the_matchload(self):
        seq = self.seq(cycles=2, cycleMatchSpeeds=[45])
        shot = next(i for i, b in enumerate(seq) if b["kind"] == "shootToGoal")
        self.assertEqual(seq[shot + 1]["kind"], "moveToPoint")
        self.assertEqual(seq[shot + 1]["maxSpeed"], 45)
        self.assertEqual(max(b["maxSpeed"] for b in self.trips(seq)[0]), 127,
                         "the first way to the matchload keeps its own")

    def test_slower_takes_longer_and_still_arrives_and_hits_nothing(self):
        times = []
        for speed in (127, 60):
            block = self.block(cycles=2, matchSpeed=speed, cycleMatchSpeeds=[speed])
            seq = pc.matchload_blocks(block, self.START, self.CTX)
            times.append(pc.estimate_seconds(seq, self.START)[0])
            sim = pc.simulate(seq, self.START)
            sx, sy, square, _into = pc.matchload_pose(block, self.CTX)
            for i, b in enumerate(seq):
                if b["kind"] == "pinPickup":
                    self.assertLess(math.hypot(sim[i][0][0] - sx, sim[i][0][1] - sy), 2.0, speed)
                    self.assertLess(abs(pc.angle_err(square, sim[i][0][2])), 8.0, speed)
            self.assertEqual(pc.route_hazards([block], self.START, self.CTX), [], speed)
        self.assertGreater(times[1], times[0] + 1.0)

    def test_async_homing_carries_on_and_is_waited_for_before_going_in(self):
        seq = self.seq(cycles=3, homeAsync=True)
        homes = [i for i, b in enumerate(seq) if b["kind"] == "homeLift"]
        self.assertEqual([seq[i]["waitLift"] for i in homes], ["NO", "NO"])
        picks = [i for i, b in enumerate(seq) if b["kind"] == "pinPickup"]
        for home, pick in zip(homes, picks[1:]):
            waits = [i for i in range(home, pick) if seq[i]["kind"] == "liftWait"]
            self.assertEqual(len(waits), 1)
            after = [b["kind"] for b in seq[waits[0] + 1:pick]
                     if b["kind"] in ("moveToPoint", "moveToPose", "turnToPoint")]
            self.assertEqual(len(after), 1, "only the last run into the loader after the wait")
        first_wait = next((i for i in range(picks[0]) if seq[i]["kind"] == "liftWait"), None)
        self.assertIsNone(first_wait, "nothing to wait for before the first pickup")

    def test_async_homing_is_not_counted_as_time_standing(self):
        waited, carried = B("homeLift"), B("homeLift", waitLift="NO")
        self.assertGreater(pc.step_seconds(waited, 0)[1], 0.5)
        self.assertEqual(pc.step_seconds(carried, 0), (0.0, 0.0))

    def test_home_lift_code_and_wire_and_reading_back(self):
        for wait, code, side in (("YES", "homeLift(true);", "0"), ("NO", "liftHomeAsync();", "1")):
            block = B("homeLift", waitLift=wait)
            self.assertEqual(pc.block_code(block), code)
            wire = pc.block_to_plan_add(block).split()
            self.assertEqual((len(wire), wire[2], wire[9]),
                             (15, str(pc.KINDS.index("homeLift")), side))
            self.assertEqual(pc.parse_auto_line(code + "  // 1: x"), block)

    def test_warns_when_the_lift_is_used_while_still_homing(self):
        said = lambda *blocks: " | ".join(pc.plan_warnings(list(blocks), self.START))
        self.assertIn("still be homing", said(B("homeLift", waitLift="NO"), B("liftToLevel")))
        self.assertNotIn("homing", said(B("homeLift"), B("liftToLevel")))

    def test_saves_reads_back_and_bad_speed_lists_are_refused(self):
        block = self.block(cycles=2, homeAsync=True, matchSpeed=90, cycleMatchSpeeds=[60],
                           goalSpeed=80, cycleGoalSpeeds=[70])
        flat, _spans = pc.expand_plan([block], self.START)
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, self.START, cpp, hpp)
            self.assertEqual(pc.read_auto_function("t", cpp)[1], [block])
            with open(cpp) as f:
                self.assertIn("liftHomeAsync();", f.read())
            with patch.object(pc, "SECTIONS_DIR", tmp):
                pc.save_section("s", {"entry": [0, 0, 0], "blocks": [block]})
                self.assertEqual(pc.load_section("s")["blocks"], [block])
                pc.save_section("s", {"entry": [0, 0, 0],
                                      "blocks": [dict(block, cycleMatchSpeeds=["fast"])]})
                with self.assertRaises(ValueError):
                    pc.load_section("s")


class ClawStaysOpenAfterTheShot(unittest.TestCase):
    CTX = RouteSafety.CTX
    START = (0.1, -58.1, 0.0)

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)
        drops = patch.object(pc, "DROP_LEVELS", list(pc.LIFT_LEVELS[1:]))
        drops.start()
        self.addCleanup(drops.stop)
        self.none, self.drop = pc.LIFT_LEVELS[0], pc.LIFT_LEVELS[1]

    def block(self, **kw):
        return B("goToMatchload", **dict({"x": -70.1, "y": -60.0, "goalX": -24, "goalY": -48,
                                          "goalSide": "LEFT", "level": self.drop}, **kw))

    def claws(self, steps):
        return [i for i, s in enumerate(steps) if s["kind"] == "claw"]

    def test_later_cycles_do_not_open_a_claw_the_shot_left_open(self):
        for pins in (False, True):
            steps = pc.matchload_blocks(self.block(cycles=3, avoidPins=pins), self.START, self.CTX)
            self.assertEqual(self.claws(steps), [0], pins)

    def test_it_is_opened_after_a_cycle_that_could_not_let_go(self):
        steps = pc.matchload_blocks(self.block(cycles=3, cycleLevels=[self.none, self.drop]),
                                    self.START, self.CTX)
        shots = [i for i, s in enumerate(steps) if s["kind"] == "shootToGoal"]
        opened = self.claws(steps)
        self.assertEqual(len(opened), 2)
        self.assertTrue(shots[1] < opened[1] < shots[2], "only after the Level1 shot")

    def test_the_same_between_blocks_and_the_simulator_agrees(self):
        blocks = [self.block(), self.block()]
        flat, spans = pc.expand_plan(blocks, self.START)
        self.assertEqual(self.claws(flat), [0])
        self.assertNotEqual(flat[spans[1][0]]["kind"], "claw")
        times, once = [], []
        pc.simulate(blocks, self.START, times=times)
        pc.simulate(flat, self.START, times=once)
        self.assertAlmostEqual(sum(times), sum(once), delta=1.0)

    def test_what_leaves_the_claw_open(self):
        on, off = B("claw", clawState="ON"), B("claw", clawState="OFF")
        lift = lambda level: B("liftToLevel", level=level)
        shot = B("shootToGoal")
        for steps, open_ in (([], False), ([on], True), ([on, off], False),
                             ([lift(self.drop), shot], True), ([lift(self.none), shot], False),
                             ([shot], False), ([on, B("pinPickup")], False),
                             ([on, B("goToPin")], False), ([on, B("moveToPoint")], True),
                             ([B("shootAtGoal", isPin="YES")], True),
                             ([self.block()], True),
                             ([self.block(cycles=2, cycleLevels=[self.none])], False)):
            self.assertEqual(pc.claw_left_open(steps), open_, [s["kind"] for s in steps])

    def test_a_claw_closed_by_hand_in_between_is_opened_again(self):
        flat, spans = pc.expand_plan([self.block(), B("claw", clawState="OFF"), self.block()],
                                     self.START)
        self.assertEqual(flat[spans[2][0]]["kind"], "claw")


class ScoringContact(unittest.TestCase):
    CTX = RouteSafety.CTX
    GOAL = (-24, -48)

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)

    def shot(self):
        return B("shootAtGoal", x=-24, y=-48, goalSide="LEFT", push=7.0)

    def goal_hits(self, blocks, start=(-48.0, -60.0, 0.0)):
        found = [(h[0], h[1]) for h in pc.route_hazards(blocks, start, self.CTX)
                 if h[1] != "wall"]
        said = [w for w in pc.plan_warnings(blocks, start) if "goal" in w.lower()]
        self.assertEqual(bool(found), bool(said), (found, said))
        return found

    def back_off(self, x=-46):
        return [B("moveToPoint", x=x, y=-48, forwards=False), B("waitUntilDone")]

    def test_a_shot_and_backing_straight_off_it_are_not_warned_about(self):
        self.assertEqual(self.goal_hits([self.shot()]), [])
        self.assertEqual(self.goal_hits([self.shot()] + self.back_off()), [])
        self.assertEqual(self.goal_hits([self.shot(), B("wait"), B("claw")] + self.back_off()), [])
        self.assertEqual(self.goal_hits([self.shot()] + self.back_off(-34) + self.back_off()), [],
                         "backing off in two goes")

    def test_a_shot_built_by_hand_is_not_warned_about_either(self):
        blocks = [B("moveToPoint", x=-30, y=-48), B("waitUntilDone"), B("liftToLevel"),
                  B("shootToGoal")]
        start = (-52.0, -48.0, 90.0)
        self.assertEqual(self.goal_hits(blocks, start), [])
        self.assertEqual(self.goal_hits(blocks + self.back_off(), start), [])

    def test_the_same_move_without_a_shot_is_still_warned_about(self):
        blocks = [B("moveToPoint", x=-30, y=-48), B("waitUntilDone"), B("claw")]
        self.assertEqual(self.goal_hits(blocks, (-52.0, -48.0, 90.0))[0], (0, self.GOAL))

    def test_driving_back_into_the_goal_after_leaving_is_warned_about(self):
        again = [B("moveToPoint", x=-27, y=-48, forwards=True), B("waitUntilDone")]
        hits = self.goal_hits([self.shot()] + self.back_off() + again)
        self.assertEqual([h[1] for h in hits], [self.GOAL])
        self.assertEqual(hits[0][0], 3)

    def test_another_goal_hit_after_a_shot_is_warned_about(self):
        away = self.back_off() + [B("moveToPoint", x=-48, y=24), B("waitUntilDone")]
        self.assertIn((-48, 24), [h[1] for h in self.goal_hits([self.shot()] + away)])

    def test_fix_hits_leaves_scoring_alone(self):
        blocks = [self.shot()] + self.back_off()
        out, changes, still = pc.reroute_hits(blocks, (-48.0, -60.0, 0.0), self.CTX)
        self.assertEqual((out, changes, still), (blocks, [], []))


class RerouteHits(unittest.TestCase):
    CTX = RouteSafety.CTX

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)

    def fix(self, blocks, start):
        before = copy.deepcopy(blocks)
        out, changes, still = pc.reroute_hits(blocks, start, self.CTX)
        self.assertEqual(blocks, before, "the plan passed in was modified")
        return out, changes, still

    def test_a_clean_plan_is_left_alone(self):
        blocks = [B("moveToPoint", x=-12, y=-20), B("waitUntilDone")]
        out, changes, still = self.fix(blocks, (-12.0, -42.0, 0.0))
        self.assertEqual((out, changes, still), (blocks, [], []))

    def test_goes_round_a_goal_in_the_way_and_still_ends_where_asked(self):
        start = (-24.0, -20.0, 180.0)
        blocks = [B("moveToPoint", x=-24, y=-66, timeout=3000), B("waitUntilDone")]
        blocks[0]["y"] = -64
        self.assertTrue(pc.route_hazards(blocks, start, self.CTX))
        out, changes, still = self.fix(blocks, start)
        self.assertTrue(changes)
        self.assertEqual(pc.route_hazards(out, start, self.CTX), [], still)

    def test_a_target_over_the_wall_is_moved_only_as_far_as_needed(self):
        start = (0.0, -40.0, 180.0)
        blocks = [B("moveToPoint", x=0, y=-66), B("waitUntilDone")]
        out, changes, still = self.fix(blocks, start)
        self.assertEqual((pc.route_hazards(out, start, self.CTX), still), ([], []))
        moved = math.hypot(out[0]["x"] - 0, out[0]["y"] + 66)
        self.assertTrue(0 < moved <= 4.5, moved)
        self.assertIn("instead of (0, -66)", changes[0])

    def test_every_change_leaves_fewer_hits_and_nothing_new(self):
        start = (0.0, -40.0, 90.0)
        blocks = [B("moveToPoint", x=0, y=-62), B("waitUntilDone"),
                  B("turnToHeading", theta=270), B("waitUntilDone"),
                  B("moveToPoint", x=-40, y=-48), B("waitUntilDone")]
        before = pc.route_hazards(blocks, start, self.CTX)
        out, _changes, _still = self.fix(blocks, start)
        after = pc.route_hazards(out, start, self.CTX)
        self.assertLess(len(after), len(before))
        self.assertFalse({h[1] for h in after} - {h[1] for h in before})
        self.assertEqual([b for b in out if b["kind"] == "turnToHeading"][0]["theta"], 270)

    def test_flags_a_change_to_a_move_the_claw_acts_after(self):
        start = (0.0, -40.0, 180.0)
        for after, flagged in ((B("claw"), True), (B("wait"), False)):
            blocks = [B("moveToPoint", x=0, y=-66), B("waitUntilDone"), after]
            changes = self.fix(blocks, start)[1]
            self.assertEqual("CHECK" in changes[0], flagged, changes)

    def test_hidden_and_self_planning_blocks_are_never_changed(self):
        start = (0.0, -40.0, 180.0)
        blocks = [B("moveToPoint", x=0, y=-68, viewHidden=True), B("waitUntilDone")]
        out, changes, still = self.fix(blocks, start)
        self.assertEqual((out, changes), (blocks, []))
        self.assertTrue(still and "hidden" in still[0], still)

    def test_says_so_when_nothing_works(self):
        start = (0.0, -40.0, 180.0)
        with patch.object(pc, "NUDGE_STEPS_IN", (0.5,)):
            out, changes, still = self.fix([B("moveToPoint", x=0, y=-66)], start)
        self.assertEqual(changes, [])
        self.assertTrue(still and "no safe change" in still[0], still)


class SmoothShot(unittest.TestCase):
    CTX = dict(pc.PLAN_CTX, size=(15.0, 13.0), avoid=True, auto=True, front=7.5, back=7.5,
               claw="FRONT", exit=6.0, pinSensor=True)
    STARTS = ((-48.0, -60.0, 0.0), (-58.0, -34.0, 120.0), (-6.0, -66.0, 270.0),
              (-60.0, -50.0, 90.0))

    def runs(self, start, claw="FRONT", **kw):
        ctx = dict(self.CTX, claw=claw)
        out = []
        for smooth in (False, True):
            block = B("shootAtGoal", **dict({"x": -24, "y": -48, "goalSide": "LEFT",
                                             "smoothMotion": smooth}, **kw))
            seq = pc.shoot_blocks(block, start, ctx)
            others = [(x, y) for x, y, _c in pc.GOALS if (x, y) != (-24, -48)]
            out.append((seq, pc._judge_shot(seq, start, (-24.0, -48.0), others, 7.5, 7.5, 13.0,
                                            claw == "FRONT")))
        return out

    def test_on_by_default(self):
        self.assertIs(B("shootAtGoal")["smoothMotion"], True)

    def test_faster_and_aimed_as_well_for_either_claw_side(self):
        saved = 0.0
        for claw in ("FRONT", "BACK"):
            for start in self.STARTS:
                (_a, exact), (_b, smooth) = self.runs(start, claw)
                saved += exact[4] - smooth[4]
                self.assertLess(math.dist(exact[0][:2], smooth[0][:2]), 1.0, (claw, start))
                self.assertLess(abs(pc.angle_err(exact[0][2], smooth[0][2])), 2.0, (claw, start))
                for got, was in zip(smooth[1], exact[1]):
                    self.assertGreaterEqual(got, min(was, pc.GOAL_R + 1.0) - 0.2, (claw, start))
                self.assertLessEqual(smooth[2], exact[2] + 0.4, (claw, start))
                self.assertLessEqual(smooth[3], max(exact[3], 13.0), (claw, start))
        self.assertGreater(saved, 4.0)

    def test_from_against_the_wall_it_rolls_off_and_curves_in_without_stopping_to_turn(self):
        start = (-39.7, -63.4, 0.0)
        ctx = dict(self.CTX, size=(17.25, 13.25), front=8.625, back=8.625)
        others = [(x, y) for x, y, _c in pc.GOALS if (x, y) != (-24, -48)]
        got = []
        for smooth in (False, True):
            seq = pc.shoot_blocks(B("shootAtGoal", x=-24, y=-48, goalSide="LEFT", isPin="YES",
                                    smoothMotion=smooth), start, ctx)
            got.append((seq, pc._judge_shot(seq, start, (-24.0, -48.0), others, 8.625, 8.625,
                                            13.25, True)))
        (_e, exact), (seq, smooth) = got
        self.assertEqual([b["kind"] for b in seq if b["kind"] not in ("waitUntilDone",)],
                         ["moveToPoint", "moveToPose", "liftToLevel", "claw"])
        self.assertGreater(seq[0]["minSpeed"], 0)       # handed over on the move
        self.assertLessEqual(smooth[2], exact[2] + pc.PIN_SMOOTH_WALL)
        self.assertLess(smooth[4], exact[4] - 1.0)

    def test_a_rear_claw_still_reverses_into_the_goal(self):
        for start in self.STARTS:
            seq = self.runs(start, "BACK")[1][0]
            into = [b for b in seq if b["kind"] in ("moveToPoint", "moveToPose")][-1]
            self.assertFalse(into["forwards"], start)

    def test_stops_less_but_never_hurries_the_aim_or_the_run_into_the_goal(self):
        (exact, _e), (smooth, _s) = self.runs(self.STARTS[0])

        def stops(seq):
            return sum(b["kind"].startswith("turn") and b["earlyExitRange"] == 0
                       or b["kind"] == "moveToPoint" and b["earlyExitRange"] == 0 for b in seq)

        self.assertLess(stops(smooth), stops(exact))
        SmoothMatchload.assert_unhurried_into_the_goal(self, smooth)

    def test_the_scoring_steps_are_the_same(self):
        for kw in ({}, {"isPin": "YES"}, {"shootLevel": pc.LIFT_LEVELS[1], "liftOnWay": "YES"}):
            (exact, _e), (smooth, _s) = self.runs(self.STARTS[0], **kw)
            actions = lambda seq: [b for b in seq if b["kind"] in ("liftToLevel", "claw",
                                                                   "shootToGoal")]
            self.assertEqual(actions(exact), actions(smooth), kw)

    def test_saves_as_one_block_and_every_step_can_be_sent(self):
        block = B("shootAtGoal", x=-24, y=-48, goalSide="LEFT")
        flat, _spans = pc.expand_plan([block], START)
        for step in flat:
            self.assertEqual(len(pc.block_to_plan_add(step).split()), 15, step["kind"])
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, START, cpp, hpp)
            self.assertEqual(pc.read_auto_function("t", cpp)[1:], ([block], []))

    def test_matchload_still_does_its_own_smoothing_only(self):
        block = B("goToMatchload", x=-70, y=-40, goalX=-24, goalY=-48, goalSide="LEFT",
                  smoothMotion=False)
        with patch.object(pc, "_smooth_shot", side_effect=AssertionError("must not be used")):
            pc.matchload_blocks(block, START, self.CTX)
            pc.matchload_blocks(dict(block, smoothMotion=True), START, self.CTX)


class GoalCorners(unittest.TestCase):
    CORNERS = ("TOP_LEFT", "TOP_RIGHT", "BOTTOM_LEFT", "BOTTOM_RIGHT")

    def test_a_tap_picks_the_nearest_side_or_corner(self):
        for side, (dx, dy) in pc.SIDE_DIR.items():
            self.assertEqual(pc.side_toward(dx * 30 + 2, dy * 30 - 2), side)

    def test_the_robot_ends_at_the_chosen_corner_facing_the_goal(self):
        for side in self.CORNERS:
            x, y, th = pc.simulate(pc.shoot_blocks(B("shootAtGoal", x=-24, y=-48, goalSide=side),
                                                   START), START)[-1][0]
            dx, dy = pc.SIDE_DIR[side]
            self.assertLess(abs(pc.angle_err(pc.heading_to(-24, -48, x, y),
                                             pc.heading_to(0, 0, dx, dy))), 20, side)
            self.assertLess(abs(pc.angle_err(pc.heading_to(x, y, -24, -48), th)), 10, side)

    def test_every_corner_is_reached_without_stopping_on_the_way(self):
        start = (-39.7, -63.4, 0.0)
        ctx = dict(pc.PLAN_CTX, size=(17.25, 13.25), front=8.625, back=8.625, claw="FRONT",
                   auto=True, avoid=True)
        for side in self.CORNERS:
            seq = pc.shoot_blocks(B("shootAtGoal", x=-24, y=-48, goalSide=side, isPin="YES"),
                                  start, ctx)
            self.assertEqual(pc.stops_short(seq), 0, side)

    def test_a_corner_facing_a_wall_keeps_clear_of_both_walls(self):
        clr = pc.goal_clearance(17.25, 13.25)
        angle, distance = pc.approach_angle((-48, -48), "BOTTOM_LEFT", clr)
        reach = 48 + distance * pc.DIAG * math.cos(math.radians(angle))
        self.assertLess(reach, pc.FIELD_IN / 2)

    def test_flipping_the_field_flips_the_corner(self):
        for mode, want in (("mirror", "TOP_RIGHT"), ("mirror_y", "BOTTOM_LEFT"),
                           ("rotate", "BOTTOM_RIGHT")):
            blocks = [B("shootAtGoal", x=-24, y=-48, goalSide="TOP_LEFT")]
            out = pc.flip_plan(blocks, START, mode)[0]
            self.assertEqual(out[0]["goalSide"], want, mode)


class GrabPinBacksOff(unittest.TestCase):
    CTX = dict(pc.PLAN_CTX, size=(17.25, 13.25), front=8.625, back=8.625, claw="FRONT",
               auto=True, avoid=True)
    GOAL = (-24, -48)

    def setUp(self):
        ctx = patch.dict(pc.PLAN_CTX, self.CTX)
        ctx.start()
        self.addCleanup(ctx.stop)

    def shot(self, side="BOTTOM_LEFT"):
        return B("shootAtGoal", x=-24, y=-48, goalSide=side, isPin="YES")

    def after_shot(self, side="BOTTOM_LEFT"):
        return pc.simulate([self.shot(side)], (-36.0, -63.4, 0.0))[-1][0]

    def goal_depths(self, moves, pin, pose):
        """How far into each goal the robot goes once the first move (the back-off) is done."""
        seen = []
        try:
            pc.simulate(moves + [pin], pose, poses=seen)
        finally:
            pc.Robot.recorder = None
        after = [p for block in seen[2:] for p in block]
        return pc.body_hits(after, 8.625, 8.625, 13.25)[1]

    def test_after_a_shot_it_backs_straight_off_before_turning(self):
        for side in ("BOTTOM_LEFT", "LEFT", "BOTTOM", "TOP_RIGHT"):
            pose, pin = self.after_shot(side), B("goToPin", x=-48, y=-48, reach=8.62)
            if pc.pin_turn_catches(pin, pose, self.CTX) is None:
                continue
            moves = pc.pin_lead_in(pin, pose, self.CTX)
            back = moves[0]
            self.assertEqual((back["kind"], back["forwards"]), ("moveToPoint", False), side)
            self.assertEqual(pc.heading_to(pose[0], pose[1], back["x"], back["y"], False) // 5,
                             pose[2] // 5, side)
            self.assertTrue(all(d <= pc.TOUCH_IN
                                for d in self.goal_depths(moves, pin, pose).values()), side)

    def test_the_turn_from_a_shot_is_caught(self):
        pose, pin = self.after_shot(), B("goToPin", x=-48, y=-48, reach=8.62)
        self.assertEqual(pc.pin_turn_catches(pin, pose, self.CTX)[:2], self.GOAL)

    def test_a_claw_on_the_back_drives_forwards_to_get_off(self):
        ctx = dict(self.CTX, claw="BACK")
        pose = pc.simulate([self.shot()], (-36.0, -63.4, 0.0))[-1][0]
        pose = (pose[0], pose[1], (pose[2] + 180.0) % 360.0)       # its back is to the goal
        pin = B("goToPin", x=-48, y=-48, reach=8.62)
        self.assertTrue(pc.pin_lead_in(pin, pose, ctx)[0]["forwards"])

    def test_in_the_open_nothing_is_added(self):
        pin = B("goToPin", x=-24, y=0, reach=8.62)
        self.assertEqual(pc.pin_lead_in(pin, (-48.0, 0.0, 20.0), self.CTX), [])

    def test_nothing_is_added_with_avoid_goals_off(self):
        pin = B("goToPin", x=-48, y=-48, reach=8.62)
        self.assertEqual(pc.pin_lead_in(pin, self.after_shot(),
                                        dict(self.CTX, avoid=False)), [])

    def test_a_grab_pin_that_turns_into_a_goal_is_warned_about(self):
        pin = B("goToPin", x=-48, y=-48, reach=8.62)
        said = pc.plan_warnings([self.shot(), pin], (-36.0, -63.4, 0.0))
        self.assertTrue(any("turning to face the pin" in w for w in said), said)
        moves = pc.pin_lead_in(pin, self.after_shot(), self.CTX)
        said = pc.plan_warnings([self.shot()] + moves + [pin], (-36.0, -63.4, 0.0))
        self.assertFalse(any("turning to face the pin" in w for w in said), said)


class PlanningSpeedAndWallStarts(unittest.TestCase):
    CTX = GrabPinBacksOff.CTX

    def shot(self):
        return B("shootAtGoal", x=-24, y=-48, goalSide="LEFT")

    def test_a_hair_nearer_the_wall_does_not_turn_the_curve_into_stop_and_turn(self):
        for start in ((-36.7, -63.9, 0.0), (-36.0, -63.4, 358.9), (-36.0, -63.1, 0.0)):
            self.assertEqual(pc.stops_short(pc.shoot_blocks(self.shot(), start, self.CTX)), 0,
                             start)

    def test_a_quick_plan_skips_the_smoothing_and_ends_in_the_same_place(self):
        start = (-36.0, -63.1, 0.0)
        full = pc.shoot_blocks(self.shot(), start, self.CTX)
        quick = pc.shoot_blocks(self.shot(), start, dict(self.CTX, quick=True))
        self.assertNotIn("moveToPose", [b["kind"] for b in quick])
        a, b = (pc.simulate(seq, start)[-1][0] for seq in (full, quick))
        self.assertLess(math.dist(a[:2], b[:2]), 1.5)

    def test_a_remembered_movement_is_the_same_as_a_fresh_one(self):
        blocks = [B("moveToPoint", x=-30, y=-30, minSpeed=60, earlyExitRange=4),
                  B("moveToPose", x=0, y=-24, theta=90), B("turnToHeading", theta=200)]

        def run():
            poses, times = [], []
            try:
                out = pc.simulate(blocks, (-48.0, -48.0, 0.0), poses=poses, times=times)
            finally:
                pc.Robot.recorder = None
            return repr((out, poses, times))

        pc._motion_cache.clear()
        fresh = run()
        self.assertEqual(run(), fresh)


class TimeoutsAllowForTheRealRobot(unittest.TestCase):
    MOVE = dict(x=0, y=0)
    FROM = (-36.0, 0.0, 90.0)

    def timeout(self, runs):
        with patch.dict(pc.CAL, {"runs": runs}):
            return pc.auto_timeout_ms(B("moveToPoint", **self.MOVE), self.FROM)

    def simulated_ms(self):
        times = []
        pc.simulate([B("moveToPoint", timeout=12000, **self.MOVE)], self.FROM, times=times)
        return times[0]

    def test_a_robot_timed_slower_than_the_simulator_gets_longer(self):
        slow = self.timeout([1.84])
        self.assertGreaterEqual(slow, self.simulated_ms() * 1.84 * 1.35 + 300)
        self.assertGreater(slow, self.timeout([]))

    def test_a_robot_timed_faster_is_not_given_less_than_the_simulator_needs(self):
        self.assertEqual(self.timeout([0.6]), self.timeout([]))

    def test_it_stays_within_its_limits(self):
        self.assertLessEqual(self.timeout([2.0]), pc.TIMEOUT_MAX_MS)
        self.assertGreaterEqual(self.timeout([]), pc.TIMEOUT_MIN_MS)


class LiftOnTheWay(unittest.TestCase):
    def setUp(self):
        self.plain, self.combo = pc.LIFT_LEVELS[1], pc.LIFT_LEVELS[2]
        levels = patch.object(pc, "COMBO_LEVELS", {self.combo})
        levels.start()
        self.addCleanup(levels.stop)

    def shot(self, **kw):
        return B("shootAtGoal", **dict({"x": -24, "y": -48, "shootLevel": self.plain}, **kw))

    def lifts(self, block):
        seq = pc.shoot_blocks(block, START)
        return seq, [(i, b["level"], b["waitLift"]) for i, b in enumerate(seq)
                     if b["kind"] == "liftToLevel"]

    def test_off_by_default_and_for_plans_saved_without_it(self):
        self.assertEqual(self.shot()["liftOnWay"], "NO")
        old = self.shot()
        del old["liftOnWay"]
        seq, lifts = self.lifts(old)
        self.assertEqual(lifts, [(len(seq) - 2, self.plain, "YES")])

    def test_sets_off_first_and_is_still_waited_for_before_the_shot(self):
        off = pc.shoot_blocks(self.shot(), START)
        seq, lifts = self.lifts(self.shot(liftOnWay="YES"))
        self.assertEqual(lifts, [(0, self.plain, "NO"), (len(seq) - 2, self.plain, "YES")])
        self.assertEqual(seq[1:], off)              # nothing else changes
        self.assertEqual(seq[-1]["kind"], "shootToGoal")

    def test_a_level_with_an_arrival_combo_is_not_sent_twice(self):
        block = self.shot(liftOnWay="YES", shootLevel=self.combo)
        self.assertEqual(len(self.lifts(block)[1]), 1)
        self.assertTrue(any("arrival combo" in w for w in pc.plan_warnings([block], START)))

    def test_not_raised_when_combos_are_unknown_or_there_is_no_level(self):
        with patch.object(pc, "COMBO_LEVELS", None):
            self.assertEqual(len(self.lifts(self.shot(liftOnWay="YES"))[1]), 1)
        current = self.shot(liftOnWay="YES", shootLevel="CURRENT")
        self.assertEqual(self.lifts(current)[1], [])
        self.assertTrue(any("CURRENT" in w for w in pc.plan_warnings([current], START)))

    def test_no_warning_when_it_works_or_is_off(self):
        for block in (self.shot(liftOnWay="YES"), self.shot(shootLevel=self.combo)):
            self.assertFalse(any("raised on the way" in w
                                 for w in pc.plan_warnings([block], START)))

    def test_a_pin_shot_can_raise_on_the_way_too(self):
        with patch.object(pc, "COMBO_LEVELS", set()):
            seq, lifts = self.lifts(self.shot(liftOnWay="YES", isPin="YES"))
        self.assertEqual([w for _i, _l, w in lifts], ["NO", "YES"])
        self.assertEqual(seq[-1]["kind"], "claw")


class ClawSide(unittest.TestCase):
    CTX = dict(pc.PLAN_CTX, size=(15.0, 15.0), avoid=False, auto=False, front=7.0, back=10.0)

    def shot(self, **kw):
        # these check the geometry of the exact moves; SmoothShot checks the smoothed ones
        return B("shootAtGoal", x=-24, y=-48, goalSide="TOP", smoothMotion=False, **kw)

    def run_shot(self, side):
        seq = pc.shoot_blocks(self.shot(), START, dict(self.CTX, claw=side))
        return seq, pc.simulate(seq, START)[-1][0]

    def test_it_is_a_robot_setting_not_a_block_parameter(self):
        self.assertNotIn("clawSide", self.shot())
        # a value left on a block in a saved plan is ignored: only the robot's setting counts
        stale = pc.shoot_blocks(self.shot(clawSide="BACK"), START, dict(self.CTX, claw="FRONT"))
        self.assertEqual(stale, self.run_shot("FRONT")[0])

    def test_the_setting_is_remembered_and_defaults_to_front(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "robot.json")
            with patch.object(pc, "ROBOT_SETTINGS_FILE", path):
                self.assertEqual(pc.load_claw_side(), "FRONT")
                pc.save_claw_side("BACK")
                self.assertEqual(pc.load_claw_side(), "BACK")
                for bad in ("{oops", "[]", '{"clawSide": "SIDEWAYS"}'):
                    with open(path, "w") as f:
                        f.write(bad)
                    self.assertEqual(pc.load_claw_side(), "FRONT", bad)

    def test_the_claw_end_finishes_facing_the_goal(self):
        for side, flip in (("FRONT", 0), ("BACK", 180)):
            x, y, heading = self.run_shot(side)[1]
            claw = (heading + flip) % 360
            self.assertLess(abs(pc.angle_err(pc.heading_to(x, y, -24, -48), claw)), 8, side)

    def test_back_turns_its_back_and_reverses_in(self):
        seq = self.run_shot("BACK")[0]
        turns = [b for b in seq if b["kind"] == "turnToPoint"]
        self.assertEqual([b["forwards"] for b in turns], [False, False])
        drives = [b["forwards"] for b in seq if b["kind"] == "moveToPoint"]
        self.assertEqual(drives, [True] * (len(drives) - 1) + [False])

    def test_each_end_stops_by_its_own_edge(self):
        for side, edge in (("FRONT", 7.0), ("BACK", 10.0)):
            seq = self.run_shot(side)[0]
            stand = [b for b in seq if b["kind"] == "moveToPoint"][-1]
            self.assertAlmostEqual(stand["y"] + 48, edge + pc.GOAL_R - pc.GOAL_PRESS_IN,
                                   delta=0.06, msg=side)


class Matchload(unittest.TestCase):
    CTX = dict(pc.PLAN_CTX, size=(15.0, 15.0), avoid=False, auto=False, front=7.5, back=7.5,
               claw="FRONT")

    def block(self, **kw):
        return B("goToMatchload", **dict({"x": -48, "y": -30, "goalX": -24, "goalY": -48,
                                          "goalSide": "LEFT"}, **kw))

    def seq(self, claw="FRONT", **kw):
        return pc.matchload_blocks(self.block(**kw), START, dict(self.CTX, claw=claw))

    @staticmethod
    def split(seq):
        at = next(i for i, b in enumerate(seq) if b["kind"] == "pinPickup")
        return seq[:at], seq[at], seq[at + 1:]

    def test_opens_the_claw_before_it_moves_and_picks_up_before_scoring(self):
        for intake in (False, True):
            seq = self.seq(getPinFromIntake=intake)
            self.assertEqual((seq[0]["kind"], seq[0]["clawState"]), ("claw", "ON"))
            self.assertFalse({"homeLift", "homeClawArm"} & {b["kind"] for b in seq},
                             "the lift and arm start where the autonomous needs them")
            before, pickup, after = self.split(seq)
            self.assertNotIn("shootToGoal", [b["kind"] for b in before])
            self.assertEqual(after[-1]["kind"], "shootToGoal")
            self.assertEqual(pickup["ms"], 1000 if intake else 500)

    def pickup(self, fitted=True, **kw):
        seq = pc.matchload_blocks(self.block(**kw), START, dict(self.CTX, pinSensor=fitted))
        return self.split(seq)

    def test_stopping_for_a_missing_pin_is_off_unless_asked_for(self):
        self.assertFalse(self.block()["stopIfNoPin"])
        off, on = self.pickup()[1], self.pickup(stopIfNoPin=True)[1]
        self.assertEqual((off["useSensor"], off["stopIfNoPin"], off["ms"]), (True, False, 500))
        self.assertEqual((on["useSensor"], on["stopIfNoPin"]), (True, True))

    def test_without_a_sensor_it_goes_closes_the_claw_and_scores(self):
        _before, pickup, after = self.pickup(fitted=False, stopIfNoPin=True)
        self.assertEqual((pickup["useSensor"], pickup["stopIfNoPin"], pickup["ms"]),
                         (False, False, 0))
        self.assertEqual(after[-1]["kind"], "shootToGoal")
        self.assertEqual(after, self.pickup(fitted=True)[2], "same way to the goal")

    def test_the_intake_never_uses_the_sensor(self):
        pickup = self.pickup(getPinFromIntake=True, stopIfNoPin=True)[1]
        self.assertEqual((pickup["useSensor"], pickup["stopIfNoPin"]), (False, False))

    def test_the_sensor_setting_is_remembered_beside_the_claw_side(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(pc, "ROBOT_SETTINGS_FILE", os.path.join(tmp, "robot.json")):
                self.assertTrue(pc.load_pin_sensor())
                pc.save_claw_side("BACK")
                pc.save_pin_sensor(False)
                self.assertEqual((pc.load_claw_side(), pc.load_pin_sensor()), ("BACK", False))
                pc.save_claw_side("FRONT")
                self.assertFalse(pc.load_pin_sensor(), "saving one setting dropped the other")

    def test_sensor_goes_in_claw_first_then_backs_away_and_turns_the_claw_to_the_goal(self):
        for claw, forwards in (("FRONT", True), ("BACK", False)):
            before, _pickup, after = self.split(self.seq(claw))
            self.assertEqual({b["forwards"] for b in before if "forwards" in b}, {forwards})
            moves = [b for b in after if b["kind"] == "moveToPoint"]
            self.assertEqual(moves[0]["forwards"], not forwards, "backs away first")
            sx, sy = pc.matchload_pose(self.block(), dict(self.CTX, claw=claw))[:2]
            self.assertAlmostEqual(math.hypot(moves[0]["x"] - sx, moves[0]["y"] - sy), 8, delta=0.1)
            turns = [b for b in after if b["kind"] == "turnToPoint"]
            self.assertTrue(turns and all(b["forwards"] == forwards for b in turns))
            self.assertEqual(moves[-1]["forwards"], forwards, "claw end goes in")

    def test_stands_square_to_the_nearest_wall_with_the_claw_edge_on_the_matchload(self):
        ctx = dict(self.CTX, front=6.0, back=10.0)
        for (mx, my), wall in (((-70, -40), 270), ((70, 20), 90), ((30, 70), 0), ((-10, -70), 180)):
            for claw, edge, flip in (("FRONT", 6.0, 0), ("BACK", 10.0, 180)):
                x, y, th, (ux, uy) = pc.matchload_pose(self.block(x=mx, y=my), dict(ctx, claw=claw))
                self.assertAlmostEqual(pc.angle_err(th, wall + flip), 0, places=6, msg=(mx, my, claw))
                self.assertAlmostEqual(x + ux * edge, mx)
                self.assertAlmostEqual(y + uy * edge, my)

    def test_lines_up_then_turns_square_and_drives_straight_in(self):
        for claw in ("FRONT", "BACK"):
            ctx = dict(self.CTX, claw=claw)
            block = self.block(x=-70, y=-40, lineUpIn=12, smoothMotion=False)
            before = self.split(pc.matchload_blocks(block, START, ctx))[0]
            sx, sy, th, _into = pc.matchload_pose(block, ctx)
            turn, _wait, last, _wait2 = before[-4:]
            self.assertEqual(turn["kind"], "turnToHeading")
            self.assertAlmostEqual(pc.angle_err(turn["theta"], th), 0, places=1)
            line_up = before[-6]
            for got, want in ((line_up["x"], sx + 12), (line_up["y"], sy),
                              (last["x"], sx), (last["y"], sy)):
                self.assertAlmostEqual(got, want, delta=0.06, msg=claw)
            x, y, heading = pc.simulate(before, START)[-1][0]
            self.assertLess(abs(pc.angle_err(th, heading)), 6, "ends facing the matchload")
            self.assertLess(math.hypot(x - sx, y - sy), 2.5)

    def test_the_intake_approach_picks_which_end_faces_the_matchload(self):
        for approach, flip in ((True, 0), (False, 180)):
            block = self.block(x=-70, y=-40, getPinFromIntake=True, forwards=approach)
            th = pc.matchload_pose(block, dict(self.CTX, claw="BACK"))[2]
            self.assertAlmostEqual(pc.angle_err(th, 270 + flip), 0, places=6)
        backing = self.block(getPinFromIntake=True, forwards=False)
        self.assertTrue(any("heading for the wall" in w
                            for w in pc.plan_warnings([backing], START)))

    def test_intake_only_reverses_to_the_goal_without_turning(self):
        for claw in ("FRONT", "BACK"):
            for approach in (True, False):
                before, pickup, after = self.split(
                    self.seq(claw, getPinFromIntake=True, forwards=approach))
                self.assertEqual({b["forwards"] for b in before if "forwards" in b}, {approach})
                self.assertTrue(pickup["getPinFromIntake"])
                moves = [b for b in after if b["kind"] == "moveToPoint"]
                self.assertTrue(moves and not any(b["forwards"] for b in moves))
                self.assertFalse([b for b in after if b["kind"].startswith(("turn", "swing"))])

    def test_the_lift_goes_up_on_the_way_unless_async_is_turned_off(self):
        self.assertEqual(self.block()["waitLift"], "NO")
        _before, _pickup, after = self.split(self.seq())
        self.assertEqual((after[0]["kind"], after[0]["waitLift"]), ("liftToLevel", "NO"))
        self.assertEqual(B("liftToLevel")["waitLift"], "YES", "other lift blocks are unchanged")

    def test_async_lift_starts_after_pickup_and_is_sent_only_once(self):
        _b, _p, after = self.split(self.seq(waitLift="NO"))
        lifts = [b for b in after if b["kind"] == "liftToLevel"]
        self.assertEqual([b["waitLift"] for b in lifts], ["NO"])
        self.assertEqual(after[0], lifts[0])
        self.assertEqual([b["kind"] for b in after[-2:]], ["liftWait", "shootToGoal"])

    def test_waiting_lift_goes_up_at_the_goal(self):
        _b, _p, after = self.split(self.seq(waitLift="YES"))
        self.assertEqual([b["kind"] for b in after[-2:]], ["liftToLevel", "shootToGoal"])
        self.assertEqual(sum(b["kind"] == "liftToLevel" for b in after), 1)
        self.assertNotIn("liftWait", [b["kind"] for b in after])

    def test_speed_limits_apply_to_every_drive(self):
        for intake in (False, True):
            moves = [b for b in self.seq(getPinFromIntake=intake, minSpeed=30, maxSpeed=70)
                     if b["kind"] == "moveToPoint"]
            self.assertTrue(all(b["maxSpeed"] == 70 and 30 <= b["minSpeed"] <= 70 for b in moves))
        silly = self.seq(minSpeed=500, maxSpeed=60)
        self.assertTrue(all(b["minSpeed"] <= b["maxSpeed"] for b in silly if "minSpeed" in b))

    def test_code_stops_the_routine_without_a_pin_and_reads_back(self):
        for block in (B("pinPickup", getPinFromIntake=True, useSensor=False, ms=900),
                      B("pinPickup", stopIfNoPin=True, ms=500),
                      B("pinPickup", useSensor=False, ms=0), B("pinPickup", waitRaise=False),
                      B("liftWait", timeout=5000)):
            code = pc.block_code(block)
            # a late lift must not end the run; a failed pickup still does
            self.assertEqual("return;" in code, block["kind"] == "pinPickup")
            self.assertEqual(pc.parse_auto_line(code + "  // 1: x"), block)

    def test_wire_format_for_the_brain(self):
        self.assertEqual((pc.KINDS.index("pinPickup"), pc.KINDS.index("liftWait")), (19, 20))
        for kw, bits in (({}, 0), ({"getPinFromIntake": True, "useSensor": False}, 3),
                         ({"useSensor": False}, 2), ({"stopIfNoPin": True}, 4),
                         ({"waitRaise": False}, 8)):
            self.assertEqual(pc.block_to_plan_add(B("pinPickup", ms=900, **kw)),
                             f"PLAN ADD 19 0 0 0 900 1 0 {bits} 127 0 0 0.6 0")
        flat, _spans = pc.expand_plan([self.block(waitLift="NO")], START)
        for b in flat:
            self.assertEqual(len(pc.block_to_plan_add(b).split()), 15, b["kind"])

    def test_saves_into_autonomous_and_comes_back_as_one_block(self):
        block = self.block(getPinFromIntake=True, waitLift="NO", minSpeed=20, maxSpeed=90)
        flat, _spans = pc.expand_plan([block], START)
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, START, cpp, hpp)
            _start, blocks, skipped = pc.read_auto_function("t", cpp)
        self.assertEqual((blocks, skipped), ([block], []))

    def test_flipping_moves_the_matchload_and_the_goal(self):
        blocks, _start = pc.flip_plan([self.block()], START, "rotate")
        b = blocks[0]
        self.assertEqual((b["x"], b["y"], b["goalX"], b["goalY"], b["goalSide"]),
                         (48, 30, 24, 48, "RIGHT"))

    def test_warns_when_the_level_can_not_drop(self):
        with patch.object(pc, "DROP_LEVELS", [pc.LIFT_LEVELS[1]]):
            warned = pc.plan_warnings([self.block(level=pc.LIFT_LEVELS[0])], START)
            fine = pc.plan_warnings([self.block(level=pc.LIFT_LEVELS[1])], START)
        self.assertTrue(any("no drop position" in w for w in warned))
        self.assertFalse(any("no drop position" in w for w in fine))


class SmoothMatchload(unittest.TestCase):
    CTX = dict(Matchload.CTX, exit=6.0, auto=True)

    def block(self, **kw):      # smooth motion is opt-in now: these are about having it on
        return Matchload.block(self, **dict({"smoothMotion": True}, **kw))

    def run_block(self, start, claw="FRONT", **kw):
        block = self.block(**kw)
        ctx = dict(self.CTX, claw=claw)
        seq = pc.matchload_blocks(block, start, ctx)
        pick = next(i for i, b in enumerate(seq) if b["kind"] == "pinPickup")
        return block, ctx, seq, pick

    def test_on_by_default(self):     # the drives' strict ends keep the matchload and goal exact
        self.assertIs(B("goToMatchload")["smoothMotion"], True)

    def test_curves_in_without_stopping_and_still_arrives_square(self):
        for claw in ("FRONT", "BACK"):
            start = (-20.0, -40.0, 270.0 if claw == "FRONT" else 90.0)
            block, ctx, seq, pick = self.run_block(start, claw, x=-70, y=-40)
            before = seq[:pick]
            self.assertNotIn("turnToHeading", [b["kind"] for b in before])
            curve = [b for b in before if b["kind"] == "moveToPose"]
            self.assertEqual(len(curve), 1)
            self.assertGreater(before[before.index(curve[0]) - 2]["earlyExitRange"], 0)
            x, y, th = pc.simulate(before, start)[-1][0]
            sx, sy, square, _ = pc.matchload_pose(block, ctx)
            self.assertLess(math.hypot(x - sx, y - sy), 2.0, claw)
            self.assertLess(abs(pc.angle_err(square, th)), 7.0, claw)

    def test_keeps_the_stop_and_turn_when_it_would_arrive_far_from_square(self):
        _b, _c, seq, pick = self.run_block((-58.0, 10.0, 180.0), x=-70, y=-40)
        self.assertIn("turnToHeading", [b["kind"] for b in seq[:pick]])
        self.assertNotIn("moveToPose", [b["kind"] for b in seq[:pick]])

    def assert_unhurried_into_the_goal(self, seq):
        """The last move into the goal runs to its end, and so does any turn after it."""
        at = max(i for i, b in enumerate(seq) if b["kind"] in ("moveToPoint", "moveToPose"))
        self.assertEqual((seq[at]["minSpeed"], seq[at]["earlyExitRange"]), (0, 0), seq[at])
        for b in seq[at + 1:]:
            if b["kind"] == "turnToPoint":
                self.assertEqual((b["minSpeed"], b["earlyExitRange"]), (0, 0), b)

    def test_never_hurries_the_way_into_the_goal(self):
        _b, _c, seq, _pick = self.run_block(START, x=-70, y=-40)
        self.assert_unhurried_into_the_goal(seq)

    def test_saves_time_without_aiming_worse_at_the_goal(self):
        results = []
        for smooth in (False, True):
            _b, _c, seq, _p = self.run_block(START, x=-70, y=-40, smoothMotion=smooth)
            x, y, th = pc.simulate(seq, START)[-1][0]
            results.append((pc.estimate_seconds(seq, START)[0],
                            abs(pc.angle_err(pc.heading_to(x, y, -24, -48), th))))
        (slow, slow_aim), (fast, fast_aim) = results
        self.assertLess(fast, slow - 0.5)
        self.assertLess(fast_aim, slow_aim + 1.0)

    def pin_runs(self, start, **kw):
        """(exact, smooth) judged: pickup pose, end pose, pin gaps, past the walls, seconds."""
        pins = [(-48.0, -48.0), (-24.0, -24.0), (-48.0, -14.0), (-20.0, -62.0)]
        out = []
        with patch.object(pc, "PINS", pins):
            for smooth in (False, True):
                block, ctx, seq, _p = self.run_block(start, avoidPins=True, smoothMotion=smooth,
                                                     **kw)
                spots = pc.matchload_pins(block)
                out.append(pc._judge(seq, start, spots, 7.5, 7.5, 13.0))
        return out

    def test_round_pins_it_is_smoother_and_no_worse(self):
        saved = 0.0
        for start in (START, (-10.0, -40.0, 0.0), (-20.0, 20.0, 180.0), (20.0, -55.0, 90.0)):
            exact, smooth = self.pin_runs(start, x=-70, y=-40)
            saved += exact[4] - smooth[4]
            for at in (0, 1):
                self.assertLess(math.hypot(smooth[at][0] - exact[at][0],
                                           smooth[at][1] - exact[at][1]), 1.0, start)
                self.assertLess(abs(pc.angle_err(exact[at][2], smooth[at][2])), 2.0, start)
            for got, was in zip(smooth[2], exact[2]):
                self.assertGreaterEqual(got, min(was, pc.PIN_SMOOTH_ROOM) - 0.2, start)
            self.assertLessEqual(smooth[3], exact[3] + 0.4, start)
        self.assertGreater(saved, 2.0, "it should save real time over the four runs")

    def test_round_pins_the_aim_at_the_goal_is_not_hurried(self):
        with patch.object(pc, "PINS", [(-48.0, -48.0)]):
            _b, _c, seq, _pick = self.run_block(START, x=-70, y=-40, avoidPins=True)
        self.assert_unhurried_into_the_goal(seq)

    def test_the_curve_saves_and_reads_back_as_one_block(self):
        block = self.block(x=-70, y=-40)
        flat, _spans = pc.expand_plan([block], (-20.0, -40.0, 270.0))
        self.assertIn("moveToPose", [b["kind"] for b in flat])
        for b in flat:
            self.assertEqual(len(pc.block_to_plan_add(b).split()), 15, b["kind"])
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, START, cpp, hpp)
            self.assertEqual(pc.read_auto_function("t", cpp)[1:], ([block], []))


class NoHookIntoTheGoal(unittest.TestCase):
    CTX = dict(pc.PLAN_CTX, size=(17.25, 13.25), front=8.625, back=8.625, avoid=True, auto=True,
               claw="FRONT", exit=6.0, pinSensor=True)
    START = (-0.1, -57.5, 0.0)

    def run_matchload(self, **kw):
        block = B("goToMatchload", **dict({"x": -69.5, "y": -60.3, "goalX": -24, "goalY": -48,
                                           "goalSide": "LEFT"}, **kw))
        seq = pc.matchload_blocks(block, self.START, self.CTX)
        first = pc._to_goal_span(seq)[0]
        poses = []
        end = pc.simulate(seq, self.START, poses=poses)[-1][0]
        frames = [p for part in poses[first:] for p in part]
        return seq, first, end, pc.overshoot_in(frames, (-24, -48), end[:2])

    def test_overshoot_is_measured_across_the_line_only(self):
        line = lambda ys: [(x, y, 90) for x, y in zip(range(-45, -45 + len(ys)), ys)]
        self.assertAlmostEqual(pc.overshoot_in(line([-60, -52, -47.4, -48]), (-24, -48),
                                               (-32, -48)), 0.6, places=6)
        self.assertEqual(pc.overshoot_in(line([-60, -52, -48.4, -48]), (-24, -48), (-32, -48)), 0)

    def test_the_users_matchload_arrives_without_a_hook(self):
        seq, first, end, over = self.run_matchload()
        self.assertLessEqual(over, pc.CURVE_OVER_IN)
        self.assertIn("moveToPose", [b["kind"] for b in seq[first:]])
        self.assertLessEqual(abs(pc.angle_err(pc.heading_to(*end[:2], -24, -48), end[2])), 1.0)
        self.assertLess(math.hypot(end[0] + 32.3, end[1] + 48), 1.0)

    def test_the_hook_was_there_without_it(self):
        with patch.object(pc, "_curve_to_goal", lambda seq, *a, **k: seq):
            pc._matchload_cache.clear()
            over = self.run_matchload()[3]
        pc._matchload_cache.clear()
        self.assertGreater(over, 0.4)

    def test_it_is_no_slower_and_keeps_the_speed_limit(self):
        with patch.object(pc, "_curve_to_goal", lambda seq, *a, **k: seq):
            pc._matchload_cache.clear()
            before = pc.estimate_seconds(self.run_matchload()[0], self.START)[0]
        pc._matchload_cache.clear()
        self.assertLess(pc.estimate_seconds(self.run_matchload()[0], self.START)[0], before)
        seq, first, _end, _over = self.run_matchload(goalSpeed=60)
        self.assertTrue(all(b["maxSpeed"] <= 60 for b in seq[first:] if "maxSpeed" in b))

    def test_smooth_motion_off_leaves_the_exact_moves(self):
        with patch.object(pc, "_curve_to_goal", side_effect=AssertionError("must not be used")):
            pc._matchload_cache.clear()
            self.run_matchload(smoothMotion=False)
            pc.shoot_blocks(B("shootAtGoal", x=-24, y=-48, goalSide="LEFT", smoothMotion=False),
                            self.START, self.CTX)
        pc._matchload_cache.clear()


class BackOutClearOfTheWall(unittest.TestCase):
    CTX = dict(pc.PLAN_CTX, size=(17.25, 13.25), front=8.625, back=8.625, avoid=True, auto=True,
               claw="FRONT", exit=6.0, pinSensor=True)
    START = (-10.0, -20.0, 0.0)

    def clearance_while_turning(self, mx, my, ctx, **kw):
        """The nearest any corner comes to a wall once the robot has begun to turn away."""
        block = B("goToMatchload", **dict({"x": mx, "y": my, "goalX": -24, "goalY": -48,
                                           "goalSide": "LEFT"}, **kw))
        seq = pc.matchload_blocks(block, self.START, ctx)
        pick = next(i for i, b in enumerate(seq) if b["kind"] == "pinPickup")
        sx, sy, square, _into = pc.matchload_pose(block, ctx)
        poses = []
        pc.simulate(seq, self.START, poses=poses)
        worst = 99.0
        for x, y, th in (p for part in poses[pick + 1:] for p in part):
            if math.hypot(x - sx, y - sy) > 30:
                break
            if abs(pc.angle_err(square, th)) > 5:
                s, c = math.sin(math.radians(th)), math.cos(math.radians(th))
                for a in (ctx["front"], -ctx["back"]):
                    for k in (6.625, -6.625):
                        worst = min(worst, 72 - max(abs(x + s * a + c * k),
                                                    abs(y + c * a - s * k)))
        return worst

    def test_goes_far_enough_even_when_asked_to_back_away_less(self):
        stand, into = (-61.0, 0.0), (-1.0, 0.0)
        for asked in (0.0, 3.0, 8.0):
            first = pc.back_out_points(stand, into, self.CTX, at_least=asked, early=3.0)
            gap = 72 + (first[0][0] if first else stand[0])
            self.assertGreaterEqual(gap, pc.turn_radius(self.CTX) + pc.TURN_CLEAR_IN, asked)
        self.assertEqual(pc.back_out_points((-30.0, 0.0), into, self.CTX), [])
        self.assertEqual(pc.back_out_points((-30.0, 0.0), into, self.CTX, at_least=8),
                         [(-22.0, 0.0)])

    def test_a_longer_edge_backs_out_further(self):
        long_back = dict(self.CTX, back=12.0)
        for ctx in (self.CTX, long_back):
            self.assertAlmostEqual(pc.turn_radius(ctx), math.hypot(max(8.625, ctx["back"]), 6.625))
        near = lambda ctx: pc.back_out_points((-61.0, 0.0), (-1.0, 0.0), ctx)[0][0]
        self.assertGreater(near(long_back), near(self.CTX))

    def backing_moves(self, spot, start=(-0.1, -57.5, 0.0), **kw):
        """(the backing-out moves of a Go to matchload at `spot`, their (speed at the end,
        pose at the end) in the simulator)."""
        block = B("goToMatchload", **dict({"x": spot[0], "y": spot[1], "goalX": -24,
                                           "goalY": -48, "goalSide": "LEFT",
                                           "smoothMotion": True}, **kw))
        seq = pc.matchload_blocks(block, start, self.CTX)
        held = pc._held_points(block, self.CTX)
        pick = next(i for i, b in enumerate(seq) if b["kind"] == "pinPickup")
        legs = [i for i, b in enumerate(seq) if i > pick and b["kind"] == "moveToPoint"
                and (b["x"], b["y"]) in held]
        poses, logs = [], []
        pc.simulate(seq, start, poses=poses, logs=logs)
        return [seq[i] for i in legs], [(abs(logs[i][-1][3]), poses[i][-1]) for i in legs]

    def test_the_users_spots_back_up_in_one_straight_motion(self):
        for spot in ((-70.1, -60.0), (-69.5, -60.3)):
            for kw in ({}, {"smoothMotion": False}, {"avoidPins": True}):
                legs, ends = self.backing_moves(spot, **kw)
                self.assertEqual(len(legs), 1, (spot, kw))
                self.assertAlmostEqual(ends[0][1][1], spot[1], delta=0.2, msg="straight")

    def test_with_a_wall_close_beside_it_the_reverse_finishes_before_turning(self):
        legs, _ends = self.backing_moves((-70.1, -60.0))
        self.assertEqual(legs[0]["earlyExitRange"], 0)
        legs, _ends = self.backing_moves((-69.5, 0.0), start=(-20.0, 0.0, 0.0))
        self.assertGreater(legs[0]["earlyExitRange"], 0, "no side wall: it may flow on")

    def test_two_parts_are_one_motion_and_the_second_really_steers(self):
        for spot in ((-69.5, -61.0), (-69.5, 61.0)):
            for kw in ({}, {"smoothMotion": False}):
                legs, ends = self.backing_moves(spot, **kw)
                self.assertEqual(len(legs), 2, (spot, kw))
                self.assertGreater(ends[0][0], 20.0, "all but stopped between the parts")
                self.assertGreater(abs(ends[1][1][1] - ends[0][1][1]), 1.0,
                                   "the second part only went straight")
                self.assertLess(abs(ends[1][1][1]), abs(spot[1]), "away from the wall")

    def test_straight_back_first_then_away_from_a_side_wall(self):
        points = pc.back_out_points((-61.0, -63.0), (-1.0, 0.0), self.CTX, at_least=8)
        self.assertEqual(len(points), 2)
        self.assertEqual(points[0][1], -63.0, "the first part is straight")
        self.assertGreaterEqual(72 + points[1][1], pc.turn_radius(self.CTX) + 1.0)

    def test_the_further_it_has_to_move_sideways_the_longer_it_reverses(self):
        lengths = []
        for across in (-60.5, -61.0, -66.0):
            first, second = pc.back_out_points((-61.0, across), (-1.0, 0.0), self.CTX)
            lengths.append(second[0] - first[0])
        self.assertTrue(lengths[0] < lengths[1] <= lengths[2], lengths)
        self.assertLessEqual(lengths[2], pc.SIDE_ARC_MAX_IN + 0.1)

    def test_no_corner_reaches_a_wall_while_turning_away(self):
        bad = []
        for spot in ((-69.5, -60.3), (-69.5, 61), (69.5, 61), (-61, -69.5), (69.5, 0), (0, 69.5)):
            for kw in ({}, {"backupIn": 0.0}, {"smoothMotion": False}, {"avoidPins": True}):
                gap = self.clearance_while_turning(*spot, self.CTX, **kw)
                if gap < 0:
                    bad.append((spot, kw, round(gap, 2)))
        self.assertEqual(bad, [])

    def test_the_intake_run_reverses_straight_off_the_wall_first(self):
        block = B("goToMatchload", x=-69.5, y=-24, goalX=-24, goalY=-48, goalSide="LEFT",
                  getPinFromIntake=True)
        seq = pc.matchload_blocks(block, self.START, self.CTX)
        pick = next(i for i, b in enumerate(seq) if b["kind"] == "pinPickup")
        first = next(b for b in seq[pick:] if b["kind"] == "moveToPoint")
        self.assertEqual((first["forwards"], first["y"], first["earlyExitRange"] <= 3), (False, -24.0, True))
        self.assertGreaterEqual(72 + first["x"], pc.turn_radius(self.CTX) + 1.0)


class SpeedToGoal(unittest.TestCase):
    block = Matchload.block
    CTX = SmoothMatchload.CTX
    PINS = [(-48.0, -48.0), (-24.0, -24.0), (-48.0, -14.0)]

    def parts(self, **kw):
        """(blocks before the pickup, moves from it to the shot, moves after the shot)."""
        with patch.object(pc, "PINS", list(self.PINS)):
            seq = pc.matchload_blocks(self.block(x=-70, y=-40, **kw), START, self.CTX, "move")
        first, end = pc._to_goal_span(seq)
        moves = lambda part: [b for b in part if "maxSpeed" in b]
        return seq[:first], moves(seq[first:end]), moves(seq[end:])

    def test_full_speed_by_default_changes_nothing(self):
        self.assertEqual(self.block()["goalSpeed"], 127)
        old = self.block(x=-70, y=-40)
        del old["goalSpeed"]
        self.assertEqual(pc.matchload_blocks(old, START, self.CTX),
                         pc.matchload_blocks(self.block(x=-70, y=-40), START, self.CTX))

    def test_limits_every_move_to_the_goal_turns_too_whatever_the_settings(self):
        for pins in (False, True):
            for smooth in (False, True):
                for intake in (False, True):
                    kw = dict(avoidPins=pins, smoothMotion=smooth, getPinFromIntake=intake,
                              goalSpeed=25, minSpeed=50)
                    to_goal = self.parts(**kw)[1]
                    self.assertTrue(to_goal)
                    for b in to_goal:
                        self.assertLessEqual(b["maxSpeed"], 25, (pins, smooth, intake, b))
                        self.assertLessEqual(b["minSpeed"], b["maxSpeed"], (pins, smooth, intake))

    def test_leaves_the_way_to_the_matchload_and_the_backing_off_at_full_speed(self):
        before, _to_goal, after = self.parts(goalSpeed=40, smoothMotion=False)
        self.assertTrue(all(b["maxSpeed"] == 127 for b in before + after if "maxSpeed" in b))

    def test_a_lower_max_speed_still_holds(self):
        for b in self.parts(maxSpeed=50, goalSpeed=90, smoothMotion=False)[1]:
            if b["kind"] == "moveToPoint":
                self.assertLessEqual(b["maxSpeed"], 50)

    def test_slower_makes_the_trip_longer_and_still_arrives(self):
        trips, ends = [], []
        for speed in (127, 70, 40):
            block = self.block(x=-70, y=-40, goalSpeed=speed)
            trips.append(pc.goal_trip_seconds(block, START, self.CTX))
            ends.append(pc.simulate(pc.matchload_blocks(block, START, self.CTX), START)[-1][0])
        self.assertTrue(trips[0] < trips[1] < trips[2], trips)
        for x, y, th in ends[1:]:
            self.assertLess(math.hypot(x - ends[0][0], y - ends[0][1]), 2.0)
            self.assertLess(abs(pc.angle_err(pc.heading_to(x, y, -24, -48), th)), 4.0)


class LeaveAtOnce(unittest.TestCase):
    block = Matchload.block
    CTX = SmoothMatchload.CTX

    def setUp(self):
        angles = patch.object(pc, "LEVEL_ANGLES", {pc.LIFT_LEVELS[0]: 0.0, pc.LIFT_LEVELS[1]: 713.0})
        angles.start()
        self.addCleanup(angles.stop)

    def pickup(self, **kw):
        kw.setdefault("smoothMotion", True)
        seq = pc.matchload_blocks(self.block(**kw), START, self.CTX)
        return next(b for b in seq if b["kind"] == "pinPickup")

    def test_drives_off_while_the_lift_rises_with_smooth_motion(self):
        level = pc.LIFT_LEVELS[1]
        self.assertFalse(self.pickup(level=level)["waitRaise"])
        self.assertFalse(self.pickup(level=level, avoidPins=True)["waitRaise"])
        self.assertTrue(self.pickup(level=level, smoothMotion=False)["waitRaise"])

    def test_a_low_level_started_on_the_way_still_waits_for_the_raise(self):
        low = pc.LIFT_LEVELS[0]
        self.assertTrue(self.pickup(level=low, waitLift="NO")["waitRaise"])
        # lifted only at the goal, the raise carries on by itself while it drives
        self.assertFalse(self.pickup(level=low, waitLift="YES")["waitRaise"])

    def test_it_saves_the_time_of_the_raise(self):
        waits, leaves = B("pinPickup", ms=500), B("pinPickup", ms=500, waitRaise=False)
        self.assertAlmostEqual(pc.step_seconds(waits, 0)[1] - pc.step_seconds(leaves, 0)[1], 0.65)


class ChoosingPins(unittest.TestCase):
    block = Matchload.block
    PINS = [(-48.0, -48.0), (-24.0, -24.0), (-24.0, 70.0), (24.0, 24.0)]

    def setUp(self):
        pins = patch.object(pc, "PINS", list(self.PINS))
        pins.start()
        self.addCleanup(pins.stop)

    def test_only_the_chosen_pins_are_avoided(self):
        self.assertEqual(pc.matchload_pins(self.block(avoidList=[[24.0, 24.0]])), [(24.0, 24.0)])
        self.assertEqual(pc.matchload_pins(self.block(avoidList=[])), [])
        self.assertEqual(pc.matchload_pins(self.block(avoidList=[[-24.0, 70.0]])),
                         pc.pin_pieces((-24.0, 70.0)), "a wall group goes as a whole")

    def test_a_block_that_never_chose_avoids_them_all(self):
        self.assertNotIn("avoidList", self.block())
        self.assertEqual(len(pc.matchload_pins(self.block())), 6)

    def test_flipping_takes_the_choice_along(self):
        block = self.block(avoidList=[[-48.0, -48.0]])
        flipped = pc.flip_plan([block], START, "rotate")[0][0]
        self.assertEqual(flipped["avoidList"], [[48.0, 48.0]])
        self.assertEqual(block["avoidList"], [[-48.0, -48.0]], "the original is left alone")

    def test_warns_when_a_chosen_pin_has_gone(self):
        block = self.block(avoidPins=True, avoidList=[[10.0, 10.0]])
        self.assertTrue(any("no longer there" in w for w in pc.plan_warnings([block], START)))

    def test_the_choice_is_kept_in_the_saved_function_and_in_sections(self):
        block = self.block(avoidPins=True, avoidList=[[24.0, 24.0]])
        flat, _spans = pc.expand_plan([block], START)
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, START, cpp, hpp)
            self.assertEqual(pc.read_auto_function("t", cpp)[1], [block])
            with patch.object(pc, "SECTIONS_DIR", tmp):
                pc.save_section("s", {"entry": [0, 0, 0], "blocks": [block]})
                self.assertEqual(pc.load_section("s")["blocks"], [block])
                pc.save_section("s", {"entry": [0, 0, 0], "blocks": [dict(block, avoidList=[5])]})
                with self.assertRaises(ValueError):
                    pc.load_section("s")


class BackOffAfterMatchload(unittest.TestCase):
    block = Matchload.block

    def tail(self, blocks, claw="FRONT"):
        """The flat blocks of the first Go to matchload that come after its shot."""
        with patch.dict(pc.PLAN_CTX, Matchload.CTX, clear=False), \
                patch.dict(pc.PLAN_CTX, {"claw": claw, "exit": 6.0}):
            flat, spans = pc.expand_plan(blocks, START)
            first = flat[spans[0][0]:spans[0][1]]
            shot = next(i for i, b in enumerate(first) if b["kind"] == "shootToGoal")
            return first, first[shot + 1:], flat

    def test_nothing_extra_when_it_is_the_last_thing_that_moves(self):
        for after in ([], [B("wait")], [B("claw")]):
            self.assertEqual(self.tail([self.block()] + after)[1], [])

    def test_backs_straight_off_the_goal_before_the_next_move(self):
        for claw, forwards in (("FRONT", False), ("BACK", True)):
            first, tail, _flat = self.tail([self.block(), B("turnToHeading", theta=90)], claw)
            self.assertEqual([b["kind"] for b in tail], ["moveToPoint", "waitUntilDone"])
            self.assertEqual(tail[0]["forwards"], forwards, claw)
            final = [b for b in first[:-len(tail)] if b["kind"] == "moveToPoint"][-1]
            # goal side LEFT: straight out to the left of where it stood
            self.assertAlmostEqual(tail[0]["y"], final["y"], delta=1.0)
            self.assertLess(tail[0]["x"], final["x"] - 6.0)

    def test_after_an_intake_run_that_reversed_in_it_pulls_out_forwards(self):
        tail = self.tail([self.block(getPinFromIntake=True), B("moveToPoint")])[1]
        self.assertTrue(tail[0]["forwards"])

    def test_going_to_the_matchload_again_backs_off_then_lowers_the_lift_before_turning(self):
        _first, tail, flat = self.tail([self.block(), self.block(y=30)])
        self.assertEqual([b["kind"] for b in tail], ["moveToPoint", "waitUntilDone", "homeLift"])
        kinds = [b["kind"] for b in flat]
        again = kinds.index("homeLift")
        self.assertLess(again, kinds.index("turnToPoint", again))
        self.assertLess(again, len(kinds) - 1 - kinds[::-1].index("pinPickup"))
        self.assertEqual(kinds.count("homeLift"), 1, "the first one must not home")

    def test_zero_turns_the_backing_off_off_but_still_lowers_the_lift(self):
        tail = self.tail([self.block(backOffIn=0), self.block()])[1]
        self.assertEqual([b["kind"] for b in tail], ["homeLift"])

    def test_follow_up(self):
        m, turn = self.block(), B("turnToHeading")
        self.assertIsNone(pc.follow_up([m], 0))
        self.assertEqual(pc.follow_up([m, turn], 0), "move")
        self.assertEqual(pc.follow_up([m, turn, m], 0), "matchload")
        self.assertEqual(pc.follow_up([m, B("liftToLevel"), turn, m], 0), "move")

    def test_two_matchloads_save_and_read_back_as_two_blocks(self):
        blocks = [self.block(), self.block(y=30)]
        flat, _spans = pc.expand_plan(blocks, START)
        with tempfile.TemporaryDirectory() as tmp:
            cpp, hpp = os.path.join(tmp, "a.cpp"), os.path.join(tmp, "a.hpp")
            with open(cpp, "w") as f:
                f.write("void runAutonomous() {}\n")
            with open(hpp, "w") as f:
                f.write("void runAutonomous();\n")
            pc.write_auto_function("t", flat, START, cpp, hpp)
            _s, back, skipped = pc.read_auto_function("t", cpp)
        self.assertEqual((back, skipped), (blocks, []))


class AvoidPins(unittest.TestCase):
    CTX = dict(Matchload.CTX, size=(15.0, 13.0), front=7.5, back=7.5)
    FROM = (-20.0, -58.0, 270.0)

    def block(self, **kw):
        return B("goToMatchload", **dict({"x": -70, "y": -58, "goalX": -24, "goalY": -48,
                                          "goalSide": "LEFT"}, **kw))

    def setUp(self):
        pins = patch.object(pc, "PINS", [(-38.0, -58.0)])     # right between the start and it
        pins.start()
        self.addCleanup(pins.stop)

    def to_loader(self, **kw):
        seq = pc.matchload_blocks(self.block(**kw), self.FROM, self.CTX)
        return seq[:next(i for i, b in enumerate(seq) if b["kind"] == "pinPickup")]

    def test_off_by_default(self):
        self.assertFalse(self.block()["avoidPins"])
        old = self.block()
        del old["avoidPins"]
        self.assertEqual(pc.matchload_blocks(old, self.FROM, self.CTX),
                         pc.matchload_blocks(self.block(), self.FROM, self.CTX))
        self.assertEqual(sum(b["kind"] in ("moveToPoint", "moveToPose") for b in self.to_loader()), 2)

    def test_goes_round_a_pin_that_is_in_the_way(self):
        off = pc.footprint_touches(self.frames(self.to_loader()), pc.PINS, 7.5, 7.5, 13.0)
        on = self.to_loader(avoidPins=True)
        self.assertEqual(off, [(-38.0, -58.0)], "the test route should hit it")
        self.assertGreater(len([b for b in on if b["kind"] == "moveToPoint"]), 2)
        self.assertEqual(pc.footprint_touches(self.frames(on), pc.PINS, 7.5, 7.5, 13.0), [])

    def frames(self, seq):
        poses = []
        pc.simulate(seq, self.FROM, poses=poses)
        return [(0.0,) + p for seen in poses for p in seen]

    def test_without_smooth_motion_it_stops_and_turns_at_each_point(self):
        seq = self.to_loader(avoidPins=True, smoothMotion=False)
        legs = [b for b in seq if b["kind"] == "moveToPoint"]
        self.assertTrue(all(b["earlyExitRange"] == 0 for b in legs))
        self.assertGreaterEqual(len([b for b in seq if b["kind"] == "turnToPoint"]), len(legs) - 1)

    def test_the_pin_at_the_matchload_or_goal_is_not_an_obstacle(self):
        with patch.object(pc, "PINS", [(-70.0, -56.0), (-24.0, -48.0), (0.0, 30.0)]):
            self.assertEqual(pc.matchload_pins(self.block()), [(0.0, 30.0)])

    def check_route(self, a, b, obstacles, size=(15.0, 13.0)):
        """Every leg and every turn of the route found is clear; returns the route."""
        path = pc.plan_route(a, b, size, goals=False, pins=obstacles)
        points = [a, *path, b]
        for p, q in zip(points, points[1:]):
            for x, y in obstacles:
                self.assertGreaterEqual(pc._swept_gap(p, q, (x, y), *size), pc.PIN_TOUCH_IN, path)
        for i in range(1, len(points) - 1):
            self.assertTrue(pc._turn_clear(*points[i - 1:i + 2], size,
                                           [(x, y, pc.PIN_TOUCH_IN) for x, y in obstacles]), path)
        return path

    def test_goes_straight_when_the_way_is_clear(self):
        self.assertEqual(self.check_route((-40.0, 0.0), (40.0, 0.0), [(0.0, 30.0)]), [])

    def test_the_detour_round_one_pin_is_nearly_the_shortest_possible(self):
        a, b = (-40.0, 0.0), (40.0, 0.0)
        path = self.check_route(a, b, [(0.0, 0.0)])
        self.assertTrue(path)
        points = [a, *path, b]
        driven = sum(math.dist(p, q) for p, q in zip(points, points[1:]))
        # passing needs half the width plus the pin: about 8.5 in off the line
        self.assertLess(driven, 2 * math.hypot(40, 8.5) + 2.0, path)

    def test_a_route_through_a_field_of_pins_is_clear_all_the_way(self):
        pins = [(0.0, 0.0), (-6.0, 30.0), (14.0, -28.0), (-24.0, -6.0)]
        self.check_route((-50.0, -5.0), (45.0, 8.0), pins)

    def test_a_turn_is_judged_by_what_it_sweeps(self):
        size = (15.0, 13.0)
        behind = [(-9.5, 0.0, 1.5)]     # 9.5 in out: inside a full spin, but not every turn
        self.assertTrue(pc._turn_clear((0, -20), (0, 0), (0, 20), size, behind))
        self.assertFalse(pc._turn_clear((0, -20), (0, 0), (20, 0), size, behind))

    def test_a_group_on_a_wall_counts_for_its_whole_width(self):
        self.assertEqual(pc.pin_pieces((-24, 70)), [(-27, 70), (-24, 70), (-21, 70)])
        self.assertEqual(pc.pin_pieces((-70, 24)), [(-70, 21), (-70, 24), (-70, 27)])
        self.assertEqual(pc.pin_pieces((24, -24)), [(24, -24)])
        with patch.object(pc, "PINS", [(-24.0, 70.0)]):
            self.assertEqual(pc.matchload_pins(self.block()), pc.pin_pieces((-24.0, 70.0)))
            self.assertEqual(pc.matchload_pins(self.block(x=-27, y=70)), [], "it is the loader")

    def test_all_eight_wall_groups_of_the_field_are_covered(self):
        groups = [p for p in pc.DEFAULT_PINS if len(pc.pin_pieces(p)) == 3]
        self.assertEqual(len(groups), 8)

    def test_a_touch_on_a_side_piece_is_reported_once_as_that_pin(self):
        ctx = dict(self.CTX)
        with patch.object(pc, "PINS", [(-48.0, -70.0)]):
            hit = pc.pin_touches(self.block(x=-70, y=-60, avoidPins=False), self.FROM, ctx)
        self.assertEqual(hit, [(-48.0, -70.0)])

    def test_footprint_touch_uses_the_heading_and_both_edges(self):
        at = lambda th: [(0.0, 0.0, 0.0, th)]
        self.assertEqual(pc.footprint_touches(at(0), [(0, 11)], 10, 5, 12), [(0, 11)])
        self.assertEqual(pc.footprint_touches(at(0), [(0, -11)], 10, 5, 12), [])
        self.assertEqual(pc.footprint_touches(at(180), [(0, -11)], 10, 5, 12), [(0, -11)])
        self.assertEqual(pc.footprint_touches(at(90), [(0, 11)], 10, 5, 12), [])

    def test_warns_when_a_pin_can_not_be_missed(self):
        with patch.object(pc, "PINS", [(-52.0, -58.0)]):     # in the straight run to the loader
            warned = pc.plan_warnings([self.block(avoidPins=True, lineUpIn=14)], self.FROM)
        self.assertTrue(any("may touch the pin at (-52, -58)" in w for w in warned), warned)

    def test_it_survives_saving_and_flipping(self):
        block = self.block(avoidPins=True)
        self.assertTrue(pc.flip_plan([block], self.FROM, "rotate")[0][0]["avoidPins"])


class Playback(unittest.TestCase):
    def flat(self):
        return [B("liftToLevel", waitLift="YES"), B("moveToPoint", x=-48, y=-24),
                B("waitUntilDone"), B("turnToHeading", theta=90), B("waitUntilDone"),
                B("wait", ms=1000), B("claw")]

    def test_takes_as_long_as_the_estimate_and_ends_where_the_simulator_does(self):
        flat = self.flat()
        frames = pc.timeline(flat, START)
        self.assertAlmostEqual(frames[-1][0], pc.estimate_seconds(flat, START)[0], places=6)
        end = pc.simulate(flat, START)[-1][0]
        for got, want in zip(frames[-1][1:4], end):
            self.assertAlmostEqual(got, want, places=6)

    def test_time_only_moves_forward_and_the_robot_never_jumps(self):
        frames = pc.timeline(self.flat(), START)
        self.assertEqual(frames[0][:4], (0.0, *START))
        for a, b in zip(frames, frames[1:]):
            self.assertGreaterEqual(b[0], a[0])
            self.assertLess(math.hypot(b[1] - a[1], b[2] - a[2]), 2.0)

    def test_stands_still_through_a_wait(self):
        frames = [f for f in pc.timeline(self.flat(), START) if f[4] == 5]
        self.assertEqual(len({f[1:4] for f in frames}), 1)

    def test_recording_does_not_leak_into_later_simulations(self):
        pc.timeline(self.flat(), START)
        self.assertIsNone(pc.Robot.recorder)

    def test_frame_lookup(self):
        frames = pc.timeline(self.flat(), START)
        self.assertEqual(pc.frame_at(frames, -1), frames[0])
        self.assertEqual(pc.frame_at(frames, 1e9), frames[-1])
        middle = frames[len(frames) // 2]
        self.assertAlmostEqual(pc.frame_at(frames, middle[0])[0], middle[0])


class SavedFunction(unittest.TestCase):
    """A plan written into autonomous.cpp and read back (Edit auto) must not come back in pieces."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.cpp = os.path.join(self.tmp.name, "autonomous.cpp")
        self.hpp = os.path.join(self.tmp.name, "autonomous.hpp")
        with open(self.cpp, "w", encoding="utf-8") as f:
            f.write("void runAutonomous() {\n}\n")
        with open(self.hpp, "w", encoding="utf-8") as f:
            f.write("void runAutonomous();\n")

    def tearDown(self):
        self.tmp.cleanup()

    def round_trip(self, blocks):
        flat, _ = pc.expand_plan(blocks, START)
        pc.write_auto_function("my_auto", flat, START, self.cpp, self.hpp)
        return pc.read_auto_function("my_auto", self.cpp)

    def test_shoot_at_goal_comes_back_as_one_block(self):
        shoot = B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT", isPin="YES", push=2.0)
        pin = B("goToPin", x=-24, y=-24, useVision=False, useIR=False)
        _start, blocks, skipped = self.round_trip([pin, shoot])
        self.assertEqual(skipped, [])
        self.assertEqual([b["kind"] for b in blocks], ["goToPin", "shootAtGoal"])
        self.assertEqual(blocks[0], pin)
        self.assertEqual(blocks[1], shoot)

    def test_saving_again_does_not_double_the_shot(self):
        shoot = B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT")
        _start, blocks, _ = self.round_trip([shoot])
        _start, again, _ = self.round_trip(blocks)
        self.assertEqual(again, blocks)

    def test_a_plan_without_a_shoot_reads_back_unchanged(self):
        plan = [B("moveToPoint", x=-48, y=-40), B("waitUntilDone"),
                B("goToPin", x=-24, y=-24, useIR=False)]
        _start, blocks, skipped = self.round_trip(plan)
        self.assertEqual(skipped, [])
        self.assertEqual([b["kind"] for b in blocks], [b["kind"] for b in plan])
        self.assertFalse(blocks[2]["useIR"])


class Blocks(unittest.TestCase):
    def test_relocalize_is_gone(self):
        self.assertNotIn("relocalize", pc.KINDS)

    def test_every_block_can_be_sent_and_exported(self):
        for b in route():
            self.assertTrue(pc.block_to_plan_add(b).startswith("PLAN ADD "))
            self.assertTrue(pc.block_code(b))
        self.assertIn("chassis.moveToPoint", pc.export_code(route(), START))

    def test_odom_reset_round_trips(self):
        b = pc.new_block("odomReset", odomLeft="NO", maxCorrection=3.5)
        self.assertEqual(pc.block_code(b), "odomReset(true, false, true, 3.5, true);")
        self.assertEqual(pc.parse_auto_line(pc.block_code(b)), b)
        self.assertEqual(pc.block_to_plan_add(b).split()[2], str(pc.KINDS.index("odomReset")))
        self.assertEqual(pc.KINDS.index("odomReset"), 16)     # == StepKind::ODOM_RESET on the brain
        self.assertIn(" 5 0 127 0 3.50 ", pc.block_to_plan_add(b))   # dirIdx mask 1 + 4

    def test_go_to_pin_sensor_flags_round_trip(self):
        # defaults export exactly as before (no extra arguments)
        plain = B("goToPin", x=-24, y=-24)
        self.assertTrue(plain["useVision"] and plain["useIR"])
        self.assertNotIn("true, true", pc.block_code(plain))
        self.assertEqual(pc.parse_auto_line(pc.block_code(plain)), plain)
        for vis, ir in ((False, True), (True, False), (False, False)):
            b = B("goToPin", x=-24, y=-24, useVision=vis, useIR=ir)
            code = pc.block_code(b)
            self.assertTrue(code.endswith(
                f"false, {str(vis).lower()}, {str(ir).lower()});"), code)
            self.assertEqual(pc.parse_auto_line(code), b)
        # an export from before the flags existed still loads with both sensors on
        old = pc.parse_auto_line("goToPin(-24.00, -24.00, 5, 3000, 127, true, 7.50, 10.00, 40);")
        self.assertTrue(old["useVision"] and old["useIR"] and not old["wallPin"])

    def test_go_to_pin_move_to_pose_round_trips(self):
        b = B("goToPin", x=-24, y=-24, usePose=True)
        self.assertFalse(B("goToPin", x=-24, y=-24)["usePose"])        # off unless asked for
        code = pc.block_code(b)
        self.assertTrue(code.endswith("false, true, true, true);"), code)
        self.assertEqual(pc.parse_auto_line(code), b)
        self.assertIn("POSE", pc.block_summary(b))
        both = B("goToPin", x=-24, y=-24, usePose=True, useIR=False)
        self.assertEqual(pc.parse_auto_line(pc.block_code(both)), both)
        self.assertEqual(pc.block_to_plan_add(b).split()[9], "8")
        self.assertEqual(pc.block_to_plan_add(both).split()[9], "12")

    def test_go_to_pin_early_exit_range(self):
        plain = B("goToPin", x=-24, y=-24)
        self.assertEqual(plain["earlyExitRange"], 2.0)              # what the robot always used
        self.assertNotIn("2.00)", pc.block_code(plain).split("40")[-1])     # nothing extra written
        b = B("goToPin", x=-24, y=-24, earlyExitRange=4.5)
        code = pc.block_code(b)
        self.assertTrue(code.endswith("false, true, true, false, 4.50);"), code)
        self.assertEqual(pc.parse_auto_line(code), b)
        self.assertIn("exit 4.5", pc.block_summary(b))
        # it goes to the brain in the minSpeed slot, which a pin drive does not otherwise use
        self.assertEqual(pc.block_to_plan_add(b).split()[11], "4.50")
        # a block without the key (an older plan) exports as it always did
        old = {k: v for k, v in plain.items() if k != "earlyExitRange"}
        self.assertEqual(pc.block_code(old), pc.block_code(plain))

    def test_shoot_at_goal_early_exit_range_sets_the_hand_over(self):
        def exits(value):
            flat, _ = pc.expand_plan([B("shootAtGoal", x=-24, y=-48, goalSide="RIGHT",
                                        drive="SMOOTH", earlyExitRange=value, smoothMotion=False)],
                                     (-60.0, -60.0, 0.0))
            return {b["earlyExitRange"] for b in flat if b["kind"] == "moveToPoint" and b["minSpeed"] > 0}
        flows = exits(9.0)
        if flows:           # (a route with no goal in the way has no points to hand over on)
            self.assertEqual(flows, {9.0})
            self.assertEqual(exits(0.0), {0.0})

    def test_go_to_pin_sensor_flags_reach_the_brain(self):
        field = lambda **kw: pc.block_to_plan_add(B("goToPin", x=-24, y=-24, **kw)).split()[9]  # the side slot
        self.assertEqual(field(), "0")
        self.assertEqual(field(wallPin=True), "1")
        self.assertEqual(field(useVision=False), "2")
        self.assertEqual(field(useIR=False), "4")
        self.assertEqual(field(wallPin=True, useVision=False, useIR=False), "7")

    def test_go_to_pin_without_the_robot_sensor_goes_on_odometry(self):
        # "robot has the claw pin sensor" off: every goToPin is sent and exported with the sensor off
        b = B("goToPin", x=-24, y=-24)
        with patch.dict(pc.PLAN_CTX, pinSensor=False):
            self.assertEqual(pc.block_to_plan_add(b).split()[9], "4")
            self.assertTrue(pc.block_code(b).endswith("false, true, false);"), pc.block_code(b))
            self.assertIn("noIR", pc.block_summary(b))
        with patch.dict(pc.PLAN_CTX, pinSensor=True):
            self.assertEqual(pc.block_to_plan_add(b).split()[9], "0")

    def test_mirror_swaps_odom_reset_sides(self):
        b = pc.new_block("odomReset", odomLeft="NO")
        out, _ = pc.flip_plan([b], START, "mirror")
        self.assertEqual((out[0]["odomLeft"], out[0]["odomRight"]), ("YES", "NO"))

    def test_export_has_no_nan(self):
        self.assertNotIn("nan", pc.export_code(route(), START).lower())


class AtomicWrite(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = os.path.join(self.tmp.name, "plan.json")

    def read(self):
        with open(self.path, encoding="utf-8", newline="") as f:
            return f.read()

    def test_creates_then_replaces_and_leaves_no_temp_file(self):
        pc.write_text_atomic(self.path, "one\r\n", newline="")
        pc.write_text_atomic(self.path, "two\r\n", newline="")
        self.assertEqual(self.read(), "two\r\n")
        self.assertEqual(os.listdir(self.tmp.name), ["plan.json"])

    def test_a_failed_write_keeps_the_old_file(self):
        pc.write_text_atomic(self.path, "old")
        with patch.object(pc.os, "replace", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                pc.write_text_atomic(self.path, "new")
        self.assertEqual(self.read(), "old")
        self.assertEqual(os.listdir(self.tmp.name), ["plan.json"])


class Sections(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        folder = patch.object(pc, "SECTIONS_DIR", os.path.join(self.tmp.name, "sections"))
        folder.start()                          # never the real folder
        self.addCleanup(folder.stop)

    def plan(self):
        return [B("moveToPoint", x=-48, y=-30), B("waitUntilDone"),
                B("turnToHeading", theta=90), B("waitUntilDone"), B("claw")]

    def test_entry_is_where_the_robot_was_and_the_wait_comes_along(self):
        section = pc.make_section(self.plan(), START, 2, 2)
        self.assertEqual([b["kind"] for b in section["blocks"]],
                         ["turnToHeading", "waitUntilDone"])
        end = pc.simulate(self.plan()[:2], START)[-1][0]
        for got, want in zip(section["entry"], end):
            self.assertAlmostEqual(got, want, places=1)
        self.assertEqual(pc.make_section(self.plan(), START, 0, 4)["entry"], list(START))

    def test_a_section_is_an_independent_copy(self):
        blocks = self.plan()
        section = pc.make_section(blocks, START, 0, 1)
        section["blocks"][0]["x"] = 10
        self.assertEqual(blocks[0]["x"], -48)

    def test_rejects_a_range_that_is_not_in_the_plan(self):
        for first, last in ((-1, 2), (3, 2), (0, 5)):
            with self.assertRaises(ValueError):
                pc.make_section(self.plan(), START, first, last)

    def test_save_and_load_round_trip(self):
        section = pc.make_section(self.plan(), START, 0, 4)
        self.assertEqual(pc.list_sections(), [])
        pc.save_section("score (left)", section)
        self.assertEqual(pc.list_sections(), ["score (left)"])
        self.assertEqual(pc.load_section("score (left)"), section)

    def test_a_name_can_not_leave_the_folder(self):
        for name in ("", "  ", "../plan", "a\\b", "c:x", "dot.dot"):
            with self.assertRaises(ValueError):
                pc.section_path(name)

    def test_a_bad_file_is_refused_whole(self):
        good = {"kind": "wait", "ms": 100}
        for data in ([], {"blocks": [good]}, {"entry": [0, 0], "blocks": [good]},
                     {"entry": [0, 0, 0], "blocks": []},
                     {"entry": [0, 0, 0], "blocks": [good, {"kind": "fly"}]},
                     {"entry": [0, 0, 0], "blocks": [{"kind": "wait", "ms": "soon"}]}):
            pc.save_section("bad", data)
            with self.assertRaises(ValueError, msg=data):
                pc.load_section("bad")

    def test_insert_position_keeps_a_move_with_its_wait(self):
        blocks = self.plan()
        self.assertEqual(pc.insert_position(blocks, None), 5)
        self.assertEqual(pc.insert_position(blocks, 0), 2)
        self.assertEqual(pc.insert_position(blocks, 1), 2)
        self.assertEqual(pc.insert_position([], None), 0)

    def test_gap_is_reported_only_when_it_matters(self):
        blocks = self.plan()
        section = pc.make_section(blocks, START, 2, 4)
        self.assertIsNone(pc.section_gap(blocks, START, 2, section))
        self.assertGreater(pc.section_gap(blocks, START, 0, section)[0], pc.SECTION_GAP_IN)
        self.assertIsNone(pc.section_gap([], START, 0, section))
        turned = {"entry": [START[0], START[1], 340.0], "blocks": [B("claw")]}
        self.assertAlmostEqual(pc.section_gap(blocks, START, 0, turned)[1], 20.0)
        turned["entry"][2] = 350.0                  # 10 deg the short way round
        self.assertIsNone(pc.section_gap(blocks, START, 0, turned))
        sets = {"entry": [60, 60, 0], "blocks": [B("setPose", x=0, y=0, theta=0)]}
        self.assertIsNone(pc.section_gap(blocks, START, 5, sets))


class Calibration(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.old = (pc.CALIBRATION_FILE, pc.CAL["runs"][:], dict(pc.CAL["extra_samples"]))
        pc.CALIBRATION_FILE = os.path.join(self.tmp.name, "cal.json")   # never the real file
        pc.CAL["runs"], pc.CAL["extra_samples"] = [], {}

    def tearDown(self):
        pc.CALIBRATION_FILE = self.old[0]
        pc.CAL["runs"], pc.CAL["extra_samples"] = self.old[1], self.old[2]
        self.tmp.cleanup()

    def flat(self):
        return [B("moveToPoint", x=-48, y=0), B("waitUntilDone"),
                B("turnToHeading", theta=90), B("waitUntilDone"), B("claw")]

    def test_learns_that_the_robot_is_slower(self):
        flat, times = self.flat(), []
        pc.simulate(flat, START, times=times)

        def real(j):
            return (times[j] / 1000 + pc.MOTION_OVERHEAD_S) * 1.25
        steps = {0: 0.01, 1: real(0), 2: 0.01, 3: real(2), 4: 0.3}
        before = pc.estimate_seconds(flat, START)[0]
        self.assertEqual(pc.update_calibration(flat, START, steps), 2)
        self.assertAlmostEqual(pc.drive_scale(), 1.25, delta=0.03)
        self.assertGreater(pc.estimate_seconds(flat, START)[0], before)
        self.assertAlmostEqual(pc.extra_seconds("claw"), 0.3)

    def test_ignores_absurd_times(self):
        self.assertEqual(pc.update_calibration(self.flat(), START,
                                               {0: 0, 1: 90.0, 2: 0, 3: 90.0}), 0)
        self.assertEqual(pc.drive_scale(), 1.0)

    def test_drift_is_how_far_from_the_simulated_end(self):
        flat = self.flat()
        sim = pc.simulate(flat, START)
        poses = {1: (sim[0][0][0] + 3, sim[0][0][1] + 4, 0), 3: (*sim[2][0][:2], 90)}
        drift = pc.step_drift(flat, START, poses)
        self.assertAlmostEqual(drift[0], 5.0, places=1)
        self.assertAlmostEqual(drift[2], 0.0, places=1)


class ClawArmAngle(unittest.TestCase):
    def test_code_reads_back_and_goes_to_the_brain(self):
        for wait in ("YES", "NO"):
            b = pc.new_block("clawArmToAngle", armAngle=135.0, waitLift=wait, timeout=1500)
            with tempfile.TemporaryDirectory() as d:
                cpp = os.path.join(d, "autonomous.cpp")
                with open(cpp, "w", encoding="utf-8") as f:
                    f.write("\n".join(("// BEGIN planner: a", "void a() {", "    " + pc.block_code(b),
                                       "}", "// END planner: a", "")))
                _start, blocks, skipped = pc.read_auto_function("a", cpp)
            self.assertEqual((blocks, skipped), ([b], []))
            fields = pc.block_to_plan_add(b).split()
            self.assertEqual(int(fields[2]), pc.KINDS.index("clawArmToAngle"))
            self.assertEqual((float(fields[5]), int(fields[9])), (135.0, 0 if wait == "YES" else 1))

    def test_never_below_home(self):
        b = pc.new_block("clawArmToAngle", armAngle=-20.0)
        self.assertEqual(pc.block_code(b), "clawArmRunAngle(0.0, false, 2000);")


class OdomSensorRays(unittest.TestCase):
    def rays(self, pose, **flags):
        block = B("odomReset", **flags)
        return {name: (a, h, t) for name, a, h, t in pc.odom_sensor_rays(pose, block, 8.5, 13.0, back_edge=9.0)}

    def test_only_the_left_and_back_sensors_are_drawn(self):
        self.assertEqual(sorted(self.rays((0.0, 0.0, 0.0))), ["B", "L"])

    def test_each_sensor_runs_from_its_mount_to_the_wall_it_faces(self):
        rays = self.rays((0.0, 0.0, 0.0))
        r6 = lambda p: tuple(round(v, 6) for v in p)
        self.assertEqual(r6(rays["L"][0]), (-6.5, 0.0))                       # left side of the robot
        self.assertEqual(r6(rays["L"][1]), (-72.0, 0.0))                      # the left wall
        self.assertEqual(r6(rays["B"][0]), (0.0, round(-(9.0 - pc.ODOM_SENSOR_BACK_IN), 6)))  # in from the back edge
        self.assertEqual(r6(rays["B"][1]), (0.0, -72.0))                      # the wall behind it

    def test_the_lines_turn_with_the_robot(self):
        rays = self.rays((0.0, 0.0, 90.0))      # facing +x: left is +y, behind is -x
        self.assertAlmostEqual(rays["L"][1][1], 72.0)
        self.assertAlmostEqual(rays["B"][1][0], -72.0)

    def test_the_info_card_lists_the_blocks_parameters(self):
        rows = pc.odom_reset_rows(B("odomReset", odomRight="NO", maxCorrection=3.5, odomHeading="NO"))
        self.assertEqual(rows, [("front / back sensor", "YES"), ("left sensor", "YES"), ("right sensor", "NO"),
                                ("max correction", "3.5 in"), ("fix heading", "NO")])

    def test_a_sensor_the_block_switches_off_is_not_drawn(self):
        self.assertEqual(list(self.rays((0.0, 0.0, 0.0), odomLeft="NO")), ["B"])
        self.assertEqual(list(self.rays((0.0, 0.0, 0.0), odomFront="NO")), ["L"])


if __name__ == "__main__":
    unittest.main()


class StrictDrives(unittest.TestCase):
    """Go to matchload / Shoot at goal drive with moveToPointStrict: on to the point, round a stall."""

    def flat(self):
        with patch.dict(pc.PLAN_CTX, dict(goalCurves=False)):
            blocks = [B("goToMatchload", x=-70.1, y=-60.0, goalX=-24, goalY=-48, goalSide="LEFT"),
                      B("moveToPoint", x=0, y=0)]
            return pc.expand_plan(blocks, (0.1, -58.1, 0.0))[0]

    def test_every_drive_of_the_expansion_is_strict_and_only_those(self):
        flat = self.flat()
        drives = [b for b in flat if b["kind"] == "moveToPoint"]
        self.assertTrue(all(b.get("strict") for b in drives[:-1]))
        self.assertFalse(drives[-1].get("strict"), "a plain moveToPoint block stays plain")

    def test_the_drives_into_the_matchload_and_the_goal_may_stop_on_contact(self):
        flat = self.flat()
        kinds = [b["kind"] for b in flat]
        for stop in ("pinPickup", "shootToGoal"):
            into = max(i for i in range(kinds.index(stop)) if kinds[i] == "moveToPoint")
            self.assertGreater(flat[into]["contactIn"], 0, stop)
            self.assertEqual((flat[into]["minSpeed"], flat[into]["earlyExitRange"]), (0.0, 0.0), stop)
        self.assertTrue(any(b.get("strict") and b["earlyExitRange"] > 0 for b in flat),
                        "smooth motion: the legs between still hand over early")
        free = [b for b in flat if b.get("strict") and b["contactIn"] == 0]
        self.assertTrue(free, "the legs in between must really arrive")

    def test_export_robot_command_and_read_back(self):
        b = next(b for b in self.flat() if b.get("strict") and b["contactIn"] > 0)
        code = pc.block_code(b)
        self.assertTrue(code.startswith("moveToPointStrict("), code)
        self.assertEqual(pc.block_to_plan_add(b).split()[8], "1")       # dir slot: strict
        back = pc.parse_auto_line(code + "  // x")
        self.assertEqual((back["kind"], back["strict"], back["contactIn"]),
                         ("moveToPoint", True, b["contactIn"]))


class DriveStraight(unittest.TestCase):
    """driveStraight: so many inches along the heading it has (brain: driveStraight)."""

    def test_kind_index_matches_the_brain(self):
        self.assertEqual(pc.KINDS.index("driveStraight"), 22)  # == DRIVE_STRAIGHT in laptop_plan.cpp
        self.assertNotIn("driveStraight", pc.MOTIONS)           # blocking: no waitUntilDone after it

    def test_export_reads_back_and_is_sent(self):
        for forwards, code in ((True, "driveStraight(8.00, 900, 60);"), (False, "driveStraight(-8.00, 900, 60);")):
            b = B("driveStraight", distance=8.0, forwards=forwards, timeout=900, maxSpeed=60)
            self.assertEqual(pc.block_code(b), code)
            self.assertEqual(pc.parse_auto_line(code), b)
            f = pc.block_to_plan_add(b).split()[2:]
            self.assertEqual(len(f), 13)
            self.assertEqual((int(f[0]), float(f[3]), int(f[5])), (22, 8.0, int(forwards)))

    def test_dragging_only_slides_along_the_heading(self):
        pose = (10.0, 20.0, 90.0)       # facing +x
        self.assertEqual(pc.straight_to(pose, 22.0, 31.0), (12.0, True))
        self.assertEqual(pc.straight_to(pose, 2.0, -5.0), (8.0, False))
        x, y = pc.straight_end(pose, B("driveStraight", distance=8.0, forwards=False))
        self.assertAlmostEqual(x, 2.0)
        self.assertAlmostEqual(y, 20.0)

    def test_the_map_goes_straight_along_the_heading(self):
        for forwards, sign in ((True, 1), (False, -1)):
            (end, _shape), = pc.simulate([B("driveStraight", distance=12.0, forwards=forwards, timeout=3000)],
                                         (0.0, 0.0, 90.0))
            self.assertAlmostEqual(end[0], 12.0 * sign, delta=1.0)
            self.assertAlmostEqual(end[1], 0.0, delta=0.1)
            self.assertAlmostEqual(end[2], 90.0, delta=0.5)


class StallReset(unittest.TestCase):
    """stallReset: drive into a wall until the drive stalls, then setPose there (brain: driveUntilStall)."""

    def test_kind_index_matches_the_brain(self):
        self.assertEqual(pc.KINDS.index("stallReset"), 21)     # == STALL_RESET in laptop_plan.cpp
        self.assertEqual(pc.KINDS.index("odomReset"), 16)
        self.assertNotIn("stallReset", pc.MOTIONS)              # blocking: no waitUntilDone after it

    def test_plan_add_carries_the_pose_direction_and_speed(self):
        b = B("stallReset", x=-70.5, y=12.0, theta=270.0, forwards=False, maxSpeed=50, minSpeed=20, timeout=1800,
              stallMs=300, stallRpm=12)
        f = pc.block_to_plan_add(b).split()
        self.assertEqual(f[:2], ["PLAN", "ADD"])
        self.assertEqual(len(f) - 2, 13)
        k, x, y, th, ms, fwd, _dir, _side, mx, mn, ex, _lead, drift = f[2:15]
        self.assertEqual((int(ex), float(drift)), (300, 12.0))  # exit = stall ms, drift = stall rpm
        self.assertEqual(int(k), 21)
        self.assertEqual((float(x), float(y), float(th)), (-70.5, 12.0, 270.0))
        self.assertEqual((int(ms), int(fwd), float(mx), float(mn)), (1800, 0, 50.0, 20.0))

    def test_new_block_has_a_max_and_a_min_speed(self):
        b = B("stallReset")
        self.assertEqual((b["maxSpeed"], b["minSpeed"]), (pc.STALL_RESET_SPEED, pc.STALL_RESET_MIN))

    def test_code_reads_back(self):
        b = B("stallReset", x=10.0, y=-70.0, theta=180.0, forwards=True, maxSpeed=70, minSpeed=25, timeout=2500,
              stallMs=250, stallRpm=6.5)
        code = pc.block_code(b)
        self.assertEqual(code, "driveUntilStall(10.00, -70.00, 180.00, true, 70, 2500, 25, 250, 6.5);")
        self.assertEqual(pc.parse_auto_line(code), b)
        # a line from before the stall time / rpm reads back with the defaults
        mid = pc.parse_auto_line("driveUntilStall(10.00, -70.00, 180.00, true, 70, 2500, 25);")
        self.assertEqual((mid["stallMs"], mid["stallRpm"]), (150, 10.0))
        # a line written before there was a min speed reads back with the default one
        old = pc.parse_auto_line("driveUntilStall(10.00, -70.00, 180.00, true, 70, 2500);")
        self.assertEqual((old["maxSpeed"], old["minSpeed"]), (70.0, pc.STALL_RESET_MIN))

    def test_simulation_ends_on_the_reset_pose_and_carries_on_from_it(self):
        reset = B("stallReset", x=-48.0, y=-70.0, theta=0.0, forwards=False)
        sim = pc.simulate([reset, B("moveToPoint", x=-48.0, y=-40.0)], START)
        self.assertEqual(sim[0][0], (-48.0, -70.0, 0.0))
        trace = sim[0][1][1]
        self.assertLess(trace[-2][1], START[1])              # it backed toward the wall first
        end = sim[1][0]
        self.assertAlmostEqual(end[1], -40.0, delta=1.5)

    def test_time_estimate_counts_the_drive(self):
        times = []
        pc.simulate([B("stallReset", x=-48.0, y=-70.0, theta=0.0, forwards=False)], START, times=times)
        moving, still = pc.step_seconds(B("stallReset"), times[0])
        self.assertGreater(moving, 0.3)
        self.assertEqual(still, 0.0)

    def test_flip_mirrors_the_reset_pose(self):
        self.assertIn("stallReset", pc.HAS_POINT)
        self.assertIn("stallReset", pc.HAS_HEADING)


class PlanCopy(unittest.TestCase):
    def test_copy_name_is_free(self):
        self.assertEqual(pc.copy_name("hapon", {"hapon"}), "hapon_copy")
        self.assertEqual(pc.copy_name("hapon", {"hapon", "hapon_copy"}), "hapon_copy2")
        self.assertEqual(pc.copy_name("hapon_copy2", {"hapon", "hapon_copy", "hapon_copy2"}), "hapon_copy3")
        self.assertEqual(pc.copy_name("My Plan", set()), "my_plan_copy")

    def test_plan_json_keeps_the_saved_format(self):
        blocks = [B("moveToPoint", x=1.0, y=2.0)]
        data = pc.plan_json([0, 0, 90], blocks, [(0, 0), (1, 2, "straight"), (3, 4, "curve", 45.0)])
        self.assertEqual(data["start"], [0, 0, 90])
        self.assertEqual(data["blocks"], [pc.without_view(b) for b in blocks])
        self.assertEqual(data["waypoints"], [[0, 0, "curve"], [1, 2, "straight"], [3, 4, "curve", 45.0]])



class SavedResetPoses(unittest.TestCase):
    """The stall reset's poses, measured once and kept by name in tools/reset_poses.json."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "reset_poses.json")

    def tearDown(self):
        import shutil
        shutil.rmtree(self.dir)

    def test_no_file_is_no_poses(self):
        self.assertEqual(pc.load_reset_poses(self.path), {})

    def test_save_load_replace_delete_keeping_the_order(self):
        pc.save_reset_pose("  left wall ", (-70.0, 12.5, -90.0), self.path)
        pc.save_reset_pose("back wall", (0.0, -70.0, 180.0), self.path)
        self.assertEqual(pc.load_reset_poses(self.path),
                         {"left wall": (-70.0, 12.5, 270.0), "back wall": (0.0, -70.0, 180.0)})
        pc.save_reset_pose("left wall", (-69.5, 12.5, 270.0), self.path)
        poses = pc.load_reset_poses(self.path)
        self.assertEqual(list(poses), ["left wall", "back wall"])
        self.assertEqual(poses["left wall"], (-69.5, 12.5, 270.0))
        pc.delete_reset_pose("left wall", self.path)
        pc.delete_reset_pose("not there", self.path)
        self.assertEqual(list(pc.load_reset_poses(self.path)), ["back wall"])

    def test_a_name_is_needed(self):
        with self.assertRaises(ValueError):
            pc.save_reset_pose("   ", (0, 0, 0), self.path)

    def test_bad_entries_are_skipped_and_a_broken_file_is_not_overwritten(self):
        with open(self.path, "w", encoding="utf-8") as f:
            f.write('{"ok": [1, 2, 3], "short": [1, 2], "text": ["a", 2, 3], "flag": [true, 2, 3]}')
        self.assertEqual(pc.load_reset_poses(self.path), {"ok": (1.0, 2.0, 3.0)})
        with open(self.path, "w", encoding="utf-8") as f:
            f.write("{not json")
        with self.assertRaises(ValueError):
            pc.load_reset_poses(self.path)
        with self.assertRaises(ValueError):
            pc.save_reset_pose("x", (0, 0, 0), self.path)
        with open(self.path, encoding="utf-8") as f:
            self.assertEqual(f.read(), "{not json")

    def test_a_block_knows_which_saved_pose_it_is_set_to(self):
        poses = {"a": (1.0, 2.0, 0.0), "b": (-70.0, 12.0, 270.0)}
        self.assertEqual(pc.reset_pose_name(B("stallReset", x=-70.0, y=12.0, theta=-90.0), poses), "b")
        self.assertEqual(pc.reset_pose_name(B("stallReset", x=1.0, y=2.0, theta=359.98), poses), "a")
        self.assertIsNone(pc.reset_pose_name(B("stallReset", x=1.0, y=2.5, theta=0.0), poses))


class SavedStartPoses(unittest.TestCase):
    """Start poses, kept by name in their own file (tools/start_poses.json)."""

    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.starts = os.path.join(self.dir, "start_poses.json")
        self.resets = os.path.join(self.dir, "reset_poses.json")

    def tearDown(self):
        import shutil
        shutil.rmtree(self.dir)

    def test_kept_apart_from_the_reset_poses(self):
        with patch.object(pc, "START_POSES_PATH", self.starts), \
                patch.object(pc, "RESET_POSES_PATH", self.resets):
            pc.save_start_pose("red left", (-60.0, -36.0, 90.0))
            pc.save_reset_pose("left wall", (-70.0, 12.0, 270.0))
            self.assertEqual(pc.load_start_poses(), {"red left": (-60.0, -36.0, 90.0)})
            self.assertEqual(pc.load_reset_poses(), {"left wall": (-70.0, 12.0, 270.0)})
            pc.delete_start_pose("red left")
            self.assertEqual(pc.load_start_poses(), {})
            self.assertEqual(list(pc.load_reset_poses()), ["left wall"])

    def test_a_start_pose_is_matched_by_its_numbers(self):
        poses = {"red left": (-60.0, -36.0, 90.0)}
        self.assertEqual(pc.saved_pose_name([-60, -36, 90], poses), "red left")
        self.assertEqual(pc.saved_pose_name((-60.02, -36.0, 450.0), poses), "red left")
        self.assertIsNone(pc.saved_pose_name((-60.0, -36.0, 91.0), poses))

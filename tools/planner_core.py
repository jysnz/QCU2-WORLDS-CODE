"""The planner's logic, with no window: blocks and their parameters, the simulator, the
time estimate and its calibration, the plan checks, flipping a plan to the other side, and
the code that turns a plan into C++ (src/autonomous.cpp) or into robot commands.

tools/path_planner.py is the window built on this; tools/tests/test_planner.py tests it
without needing a screen. Run:  python -m unittest discover tools/tests
"""

import bisect
import copy
import functools
import heapq
import itertools
import json
import math
import os
import re
import shutil
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
FIELD_PNG = os.path.join(HERE, "field.png")
PLANS_DIR = os.path.join(HERE, "plans")
EXPORT_PATH = os.path.join(HERE, "exported_path.cpp")

FIELD_IN = 144.0            # field is 12 ft square
# tools/field.png is not exactly centred: its pins sit 0.55 in left of and 0.33 in above where they
# really are (measured from the pin centres). The render is drawn shifted by this much, (right, down)
# in inches, so the rings and goals land on it.
FIELD_IMG_SHIFT_IN = (0.55, 0.33)
FIELD_BG = "#12141a"        # map ground and window chrome (deep blue-black)
PANEL_BG = "#1a1d24"        # the side panel and the cards in it
INPUT_BG = "#0f1116"        # text entries and the block list, a step darker
CARD_BORDER = "#2b303b"     # hairline round every card and entry
BTN_BG = "#272c37"          # plain buttons...
BTN_HOVER = "#323948"       # ...hovered
TEXT = "#e8eaf0"            # main text
MUTED = "#8b92a1"           # captions and hints
ACCENT = "#7c9cff"          # the one accent colour: tabs, focus rings, card titles
ACCENT_HI = "#9db4ff"
PATH_GREEN = "#8bd13f"     # the route line
PATH_SEL = "#c6f27a"        # ...the selected block's leg
PREVIEW = "#4fc3f7"         # the motion being placed, before Apply
EXIT_COL = "#ff9f1c"        # earlyExitRange ring: the motion ends once the robot is inside it
EXIT_OFF = "#8a8a8a"        # ...the same ring when minSpeed is 0 and lemlib ignores it
MERGE_GOLD = "#FFD54A"      # points picked for merging, and the Merge button while it's on
FN_BG = "#1a1d24"           # the robot functions section (same card as the rest)
PURPLE = "#7a5cd6"          # path points and the robot footprint
POINT_FILL = "#4b3d8f"      # the inside of a path point
END_BOX = "#b9a6ff"         # the robot footprint at the end of a path
DEFAULT_ROBOT_IN = 15.0    # robot length / width until set in the window
MAP_PX = 500               # map is drawn this many px square
# tools/field.png must be MAP_PX square: without Pillow, Tk can only scale
# an image by whole numbers, so anything else would land skewed on the grid.

# ─── Block definitions ──────────────────────────────────────────────────────
# Order == StepKind on the brain (PLAN ADD sends the index).
KINDS = ["turnToHeading", "turnToPoint", "swingToHeading", "swingToPoint",
         "moveToPoint", "moveToPose", "wait", "setPose", "waitUntilDone",
         "liftToLevel", "claw", "homeLift", "goToPin", "shootToGoal", "autoGrabPin", "shootAtGoal",
         "odomReset", "liftCombo", "homeClawArm",
         "pinPickup", "liftWait",       # what Go to matchload needs from the brain
         "stallReset",                  # 21: drive into a wall until it stalls, then set the pose there
         "driveStraight",               # 22: so many inches along the heading it has
         "goToMatchload",               # (like shootAtGoal, never reaches it)
         "liftToAngle",                 # 24: the lift to any angle
         "holdTurn",                    # 25: turn in place, holding the spot
         "clawArmToAngle",              # 26: the claw arm motor to any angle
         "holdPose"]                    # 27: stay where it is; pushed off, drive back (end of the auton)
# index 16 = StepKind::ODOM_RESET (15 is the brain's RELOCALIZE; shootAtGoal never reaches it)
MOTIONS = set(KINDS[:6])   # the ones that actually drive (async on the robot)
# goToPin drives too, but it is one blocking call (open claws, lift, drive, close claws), so it
# is placed on the map like a motion and never gets a waitUntilDone after it.
# blocks that stay ONE editable block in the plan and are expanded into ordinary ones to be run
EXPANDED = ("shootAtGoal", "goToMatchload")
PLACED_ON_MAP = MOTIONS | {"goToPin"} | set(EXPANDED)
# "shootAtGoal" stays in the plan as ONE block with its own parameters. Wherever the robot has to
# run it (the map, the upload, the export) it is expanded by shoot_blocks() into ordinary blocks:
# the way round the goals, the last drive in, a turn to face the goal and shootToGoal. So the brain
# and the exported code need to know nothing about it.
PIN_COLOR = "#ff9f43"      # the disc and ring on a pin you have chosen
PIN_HINT = "#d9b45a"       # the faint rings on every pin while you are choosing one
PIN_PICK_PX = 16           # a tap this close (map px) to a pin selects it
PIN_RING_PX = 15           # radius of the ring drawn around the chosen pin
# Where the pins sit on the field (inches, origin at the centre, +y up), read off tools/field.png.
# Left out on purpose: the plain yellow dots in a dark ring ((-24, 48), (-48, 24), (0, 0),
# (48, -24), (24, -48)).
DEFAULT_PINS = [(48, 48), (24, 24), (-24, -24), (-48, -48),     # yellow, on the white diagonal lines
                (-48, 48), (-24, 24), (24, -24), (48, -48),     # the four coloured crosses
                (-24, 70), (24, 70), (-24, -70), (24, -70),     # on the walls
                (-70, 24), (-70, -24), (70, 24), (70, -24)]
# The pins can be moved / added / deleted in the planner (Edit pins, P); the list is kept in
# tools/pins.json so the changes stay between runs. PINS is edited in place, never rebound.
PINS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pins.json")


def _load_pins():
    try:
        with open(PINS_FILE, encoding="utf-8") as f:
            return [(float(x), float(y)) for x, y in json.load(f)["pins"]]
    except (OSError, ValueError, KeyError, TypeError):
        return list(DEFAULT_PINS)


def save_pins():
    try:
        with open(PINS_FILE, "w", encoding="utf-8") as f:
            json.dump({"pins": [list(p) for p in PINS]}, f, indent=1)
    except OSError:
        pass


PINS = _load_pins()

# The goals (inches, origin at the centre, +y up), read off tools/field.png: the black ones with a
# yellow pin in them, and the red and blue ones. The robot routes round them (see avoid_route).
GOALS = [(-24, 48, "black"), (-48, 24, "black"), (0, 0, "black"), (48, -24, "black"),
         (24, -48, "black"), (24, 48, "blue"), (48, 24, "blue"), (-48, -24, "red"),
         (-24, -48, "red")]
GOAL_R = 2.7                # radius of a goal, inches (as drawn on tools/field.png)
GOAL_PRESS_IN = 3.0         # a shot drives this far past touching the goal, so the front is pressed on it
GOAL_PAD = 2.5              # extra room kept round (goal + half the robot), inches
GOAL_COLORS = {"black": "#9aa0ad", "red": "#ff6b6b", "blue": "#5aa9ff"}
DIAG = math.sqrt(0.5)
SIDE_DIR = {"TOP": (0, 1), "BOTTOM": (0, -1), "LEFT": (-1, 0), "RIGHT": (1, 0),
            "TOP_LEFT": (-DIAG, DIAG), "TOP_RIGHT": (DIAG, DIAG),          # the corners
            "BOTTOM_LEFT": (-DIAG, -DIAG), "BOTTOM_RIGHT": (DIAG, -DIAG)}
GOAL_SIDES = list(SIDE_DIR)


def side_toward(dx, dy):
    """The side or corner of a goal that lies nearest the direction (dx, dy) from its centre."""
    return max(SIDE_DIR, key=lambda s: SIDE_DIR[s][0] * dx + SIDE_DIR[s][1] * dy)
FIELD_LIMIT = 66.0          # waypoints stay inside +-66 in


def goal_clearance(robot_len, robot_wid):
    """How far the robot's centre must stay from a goal's centre where it can turn on the spot
    (a waypoint, a stopping point): its footprint then sweeps a circle of half the diagonal."""
    return GOAL_R + math.hypot(robot_len, robot_wid) / 2.0 + GOAL_PAD


def _seg_dist(a, b, p):
    """Distance from point p to segment a-b, and how far along (0..1) the closest point is."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(a[0] + t * dx - p[0], a[1] + t * dy - p[1]), t


def _swept_gap(a, b, p, length, width):
    """How far point p is from the area a robot of `length` (along its heading) x `width` sweeps
    driving a -> b facing along the leg: its footprint slid from a to b. 0 or less = inside."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    if L < 1e-9:
        return math.hypot(p[0] - a[0], p[1] - a[1]) - math.hypot(length, width) / 2.0
    ux, uy = dx / L, dy / L
    u = (p[0] - a[0]) * ux + (p[1] - a[1]) * uy        # along the leg, from a
    v = -(p[0] - a[0]) * uy + (p[1] - a[1]) * ux       # across it
    du = max(0.0, abs(u - L / 2.0) - (L / 2.0 + length / 2.0))   # past the front / back of the sweep
    dv = max(0.0, abs(v) - width / 2.0)                          # beside its sides
    if du == 0.0 and dv == 0.0:
        return -min(width / 2.0 - abs(v), L / 2.0 + length / 2.0 - abs(u - L / 2.0))
    return math.hypot(du, dv)


def avoid_route(a, b, size, depth=4, goals=None):
    """Waypoints (not including a or b) that take the robot (size = (length, width), length along
    its heading) from a to b without its footprint coming within GOAL_R + GOAL_PAD of any goal.
    A leg is checked with the footprint turned along it, so a long robot passing a goal sideways
    needs only half its width of room, and each goal in the way is passed on whichever side gives
    the shorter way round. An empty list means the straight way is already clear. A goal the leg
    starts or ends right beside is left alone: being there is the point of the leg."""
    length, width = size
    turn = goal_clearance(length, width)          # where it spins: a waypoint, an end of a leg
    need = GOAL_R + GOAL_PAD
    if goals is None:
        goals = [g for g in GOALS
                 if math.hypot(g[0] - a[0], g[1] - a[1]) >= turn * 0.85
                 and math.hypot(g[0] - b[0], g[1] - b[1]) >= turn * 0.85]
    best_g, best_t = None, 1e9
    for g in goals:
        if _swept_gap(a, b, g, length, width) < need - 0.01:
            t = _seg_dist(a, b, g)[1]
            if t < best_t:
                best_g, best_t = g, t
    if best_g is None or depth <= 0:
        return []
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy) or 1.0
    nx, ny = -dy / L, dx / L                 # unit normal of the line a -> b
    best, bestLen = None, None
    for sign in (1, -1):
        r = turn * 1.15                      # the waypoint is a place it turns: give it room
        w = (max(-FIELD_LIMIT, min(FIELD_LIMIT, best_g[0] + sign * nx * r)),
             max(-FIELD_LIMIT, min(FIELD_LIMIT, best_g[1] + sign * ny * r)))
        path = avoid_route(a, w, size, depth - 1, goals) + [w] + avoid_route(w, b, size, depth - 1, goals)
        pts = [a] + path + [b]
        length_ = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:]))
        # a way that still clips a goal is worse than any that doesn't
        bad = sum(1 for p, q in zip(pts, pts[1:]) for g in goals
                  if _swept_gap(p, q, g, length, width) < need - 0.5)
        score = length_ + 1000.0 * bad
        if bestLen is None or score < bestLen:
            best, bestLen = path, score
    return best


PIN_TURN_FREE_DEG = 5.0     # a turn this small sweeps nothing worth backing off for
PIN_TURN_ROOM_IN = 0.5      # the room a turn is given at a spot the robot backs off to
PIN_BACK_MAX_IN = 30.0      # the furthest it backs off before turning for a pin
TOUCH_IN = 0.25             # this far into a goal is more than the simulator's rounding


def pin_stop(b, pose):
    """Where the robot's centre ends goToPin `b` from `pose`: `reach` short of the pin when it
    drives forwards at it, otherwise on the pin."""
    dx, dy = b["x"] - pose[0], b["y"] - pose[1]
    dist = math.hypot(dx, dy)
    reach = b.get("reach", 0.0)
    if b.get("forwards", True) and reach > 0 and dist > reach:
        return (b["x"] - dx / dist * reach, b["y"] - dy / dist * reach)
    return (b["x"], b["y"])


def turn_catches(pose, target, ctx, room=0.0):
    """The goal (x, y) the robot's outline, grown by `room`, runs into turning on the spot at
    `pose` to the compass heading `target` (the short way), or None. A goal it is already
    against as the turn starts counts: turning there drags along it."""
    turn = (target - pose[2] + 180.0) % 360.0 - 180.0
    if abs(turn) <= PIN_TURN_FREE_DEG:
        return None
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    steps = int(abs(turn) / 3.0) + 1
    swept = [(pose[0], pose[1], pose[2] + turn * n / steps) for n in range(steps + 1)]
    into = body_hits(swept, front + room, back + room, ctx["size"][1] + 2 * room)[1]
    worst = max(into, key=into.get, default=None)
    return worst if worst is not None and into[worst] > TOUCH_IN else None


def pin_turn_catches(b, pose, ctx, via=(), room=0.0):
    """The goal that the turn goToPin `b` starts with would run into from `pose`, or None.
    With waypoints `via` it is the turn towards the first of them."""
    forwards = bool(b.get("forwards", True))
    if not via and forwards and \
            math.hypot(b["x"] - pose[0], b["y"] - pose[1]) <= b.get("reach", 0.0):
        return None                 # the claw is already on the pin: nothing turns
    tx, ty = via[0] if via else (b["x"], b["y"])
    return turn_catches(pose, heading_to(pose[0], pose[1], tx, ty, forwards), ctx, room)


def pin_lead_in(b, pose, ctx=None):
    """The moves to put in front of goToPin `b`, started from `pose`, to keep off the goals;
    [] when it can simply go. When the turn towards the pin would run into a goal, the robot
    first drives straight away from it, only as far as the simulator needs to show that the turn
    and everything after it stay clear. Then come any waypoints round goals on the way. The
    blocks are marked pinLead, so they can be worked out again if the pin changes."""
    ctx = ctx or PLAN_CTX
    if not ctx["avoid"]:
        return []
    size = ctx["size"]
    front, back = (ctx.get(k, size[0] / 2.0) for k in ("front", "back"))
    forwards = bool(b.get("forwards", True))

    def drive(p, ahead):
        return [dict(new_block("moveToPoint", x=round(p[0], 2), y=round(p[1], 2),
                               forwards=ahead), pinLead=True),
                dict(new_block("waitUntilDone"), pinLead=True)]

    def route(at):
        return plan_route((at[0], at[1]), pin_stop(b, at), size, True)

    def timed(moves):
        if ctx.get("auto", True):
            at = tuple(pose)
            for m in moves:
                if m["kind"] in TIMED_KINDS:
                    m["timeout"] = auto_timeout_ms(m, at)
                at = simulate([m], at)[0][0]
        return moves

    direct = route(pose)
    plain = [m for p in direct for m in drive(p, forwards)]
    goal = pin_turn_catches(b, pose, ctx, direct)
    if goal is None:
        return timed(plain)

    s, c = math.sin(math.radians(pose[2])), math.cos(math.radians(pose[2]))
    ahead = (goal[0] - pose[0]) * s + (goal[1] - pose[1]) * c >= 0
    way = -1.0 if ahead else 1.0        # straight away from the goal: backwards if it's in front
    wall0, into0 = body_hits([tuple(pose)], front, back, size[1])
    for step in range(2, int(PIN_BACK_MAX_IN * 2) + 1):
        far = step * 0.5
        spot = (pose[0] + way * s * far, pose[1] + way * c * far, pose[2])
        wall, into = body_hits([spot], front, back, size[1])
        if wall > max(wall0, 0.0) + HIT_IN or \
                any(d > into0.get(g, 0.0) + HIT_IN for g, d in into.items()):
            break                       # backing any further runs into something else
        via = route(spot)
        if pin_turn_catches(b, spot, ctx, via, PIN_TURN_ROOM_IN) is not None:
            continue
        moves = drive(spot, way > 0) + [m for p in via for m in drive(p, forwards)]
        seen = []
        try:
            simulate(moves + [b], tuple(pose), poses=seen)
        finally:
            Robot.recorder = None
        after = [p for block in seen[2:] for p in block]     # everything once it has backed off
        if all(d <= TOUCH_IN for d in body_hits(after, front, back, size[1])[1].values()):
            return timed(moves)
    return timed(plain)                 # no clean way off: plan_warnings says so


PIN_END_IN = 6.0       # a pin this near where a leg starts or ends is what the leg is there for
PIN_TOUCH_IN = 1.5     # a pin whose centre comes this near the robot's outline counts as touched


ROUTE_GRID_IN = 3.0    # ...one search for a way round the pins looks over a grid this fine
ROUTE_RING = 16        # how many places round each obstacle a route round the pins can turn at
ROUTE_TURN_IN = 2.0    # what stopping to turn counts as, in inches: no corner to save a hair


WALL_SLACK_IN = 0.25    # a corner this little past a wall is within what the simulator can tell
HIT_IN = 0.5            # the robot's body this far past a wall, or into a goal, is a hit


def _over_wall(x, y, heading, size):
    """How far a robot of `size` centred on (x, y), facing `heading` (radians), pokes past a
    wall. Negative: the room it has left."""
    length, width = size
    s, c = abs(math.sin(heading)), abs(math.cos(heading))
    return max(abs(x) + s * length / 2.0 + c * width / 2.0,
               abs(y) + c * length / 2.0 + s * width / 2.0) - FIELD_IN / 2


def body_hits(poses, front, back, width, skip=()):
    """(how far past a wall, {goal (x, y): how far into it}) over `poses` [(x, y, heading deg)],
    the worst of each. Goals in `skip` are not counted: the one being scored on."""
    wall, into = 0.0, {}
    reach = math.hypot(max(front, back), width / 2.0)
    for x, y, heading in poses:
        near_wall = max(abs(x), abs(y)) + reach > FIELD_IN / 2
        near = [g for g in GOALS if abs(g[0] - x) < reach + GOAL_R and abs(g[1] - y) < reach + GOAL_R]
        if not near_wall and not near:
            continue
        s, c = math.sin(math.radians(heading)), math.cos(math.radians(heading))
        if near_wall:
            for a in (front, -back):
                for side in (-width / 2.0, width / 2.0):
                    wall = max(wall, abs(x + s * a + c * side) - FIELD_IN / 2,
                               abs(y + c * a - s * side) - FIELD_IN / 2)
        for gx, gy, _colour in near:
            if (gx, gy) in skip:
                continue
            dx, dy = gx - x, gy - y
            along = dx * s + dy * c
            past = max(along - front, -back - along, 0.0)
            depth = GOAL_R - math.hypot(past, max(abs(dx * c - dy * s) - width / 2.0, 0.0))
            if depth > into.get((gx, gy), 0.0):
                into[(gx, gy)] = depth
    return wall, into


def _driven(seq, pose):
    """Every pose the simulated robot passes through running `seq` from `pose`."""
    poses = []
    try:
        simulate(seq, tuple(pose), poses=poses)
    finally:
        Robot.recorder = None
    return [p for seen in poses for p in seen]


def _harm(seq, pose, ctx, skip=()):
    """How badly `seq` hits walls and goals, as one number: 0 is clean. What the robot is
    already touching as it starts is not the route's doing."""
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    width = ctx["size"][1]
    was_wall, was_into = body_hits([tuple(pose)], front, back, width, skip)
    wall, into = body_hits(_driven(seq, pose), front, back, width, skip)
    worst = max(0.0, wall - max(was_wall, 0.0) - HIT_IN)
    return worst + sum(max(0.0, d - was_into.get(g, 0.0) - HIT_IN) for g, d in into.items())


def plan_route(a, b, size, goals=True, pins=()):
    """Waypoints from a to b: the shortest way found that keeps the robot's body off the walls,
    the goals (if `goals`) and any `pins` given, turning only where it has room to. An empty
    list: the straight way is clear, nothing is to be avoided, or no way was found. When no way
    keeps off the pins as well, the goals are still gone round: they can't be pushed aside, and
    the pins that leaves in the way are warned about (pin_touches)."""
    if not goals and not pins:
        return []
    # (x, y, how big it is)
    obstacles = tuple((float(x), float(y), GOAL_R) for x, y, _c in GOALS) if goals else ()
    obstacles += tuple((float(x), float(y), PIN_TOUCH_IN) for x, y in pins)
    ends = (round(a[0], 1), round(a[1], 1)), (round(b[0], 1), round(b[1], 1))
    path = _search_route(ends[0], ends[1], tuple(size), obstacles)
    if path is None and goals and pins:
        path = _search_route(ends[0], ends[1], tuple(size),
                             tuple(o for o in obstacles if o[2] == GOAL_R))
    return list(path or ())


@functools.lru_cache(maxsize=1024)     # the map re-simulates all the time
def _search_route(a, b, size, obstacles):
    length, width = size
    half_diag = math.hypot(length, width) / 2.0
    def clear(p, q):
        if p != q:      # driving the leg, nose along it, no corner may be past a wall
            along = math.atan2(q[0] - p[0], q[1] - p[1])
            for r in (p, q):
                if r not in (a, b) and _over_wall(r[0], r[1], along, size) > WALL_SLACK_IN:
                    return False
        for o in obstacles:
            need = o[2] + 0.5
            # a leg that starts or ends close to something can only be asked not to get closer
            # than it has to be there; anywhere else along it the full room still counts
            for end in (a, b):
                if end in (p, q):
                    need = min(need, math.hypot(o[0] - end[0], o[1] - end[1]) - width / 2.0 - 0.5)
            if _swept_gap(p, q, o, length, width) < need:
                return False
        return True

    if clear(a, b):
        return ()
    limit = min(FIELD_LIMIT, FIELD_IN / 2 - width / 2.0)

    def safe(before, here, after):      # the turn at `here`, going from one leg to the next
        return _turn_clear(before, here, after, size, obstacles)

    def whole(path):
        points = (a,) + tuple(path) + (b,)
        return all(clear(p, q) for p, q in zip(points, points[1:])) and \
            all(safe(*points[i - 1:i + 2]) for i in range(1, len(points) - 1))

    # Routes are looked for keeping room to spin right round at every turn, then less. The tighter
    # ones are shorter, and fine wherever the part of a turn actually made misses everything.
    # Two searches, each good where the other is coarse.
    best, fallback = [], None
    for room in (half_diag, (half_diag + width / 2.0) / 2.0, width / 2.0):
        if room == width / 2.0 and best:
            break                       # the tightest is only for when nothing else is safe
        for search in (_shortest_route, _grid_search):
            path = search(a, b, obstacles, room + 0.5, clear, limit)
            if path is None:
                continue
            fallback = path if fallback is None else fallback
            if whole(path):
                best.append(_pull_tight(a, b, path, limit, clear, safe))
    if best:
        return min(best, key=lambda p: _route_cost(a, p, b))
    return fallback         # not wholly safe (the warnings will say), or None: no way at all


def _turn_clear(before, here, after, size, obstacles):
    """Whether the robot, stopped at `here`, can turn from the leg arriving from `before` to the
    one leaving for `after` (the short way) without its outline reaching an obstacle."""
    length, width = size
    near = [o for o in obstacles
            if math.hypot(o[0] - here[0], o[1] - here[1]) < math.hypot(length, width) / 2 + o[2] + 1]
    by_wall = max(abs(here[0]), abs(here[1])) + math.hypot(length, width) / 2 > FIELD_IN / 2
    if not near and not by_wall:
        return True
    first = math.atan2(here[0] - before[0], here[1] - before[1])       # compass: from +y, to +x
    turn = (math.atan2(after[0] - here[0], after[1] - here[1]) - first + math.pi) % math.tau - math.pi
    steps = max(1, int(abs(turn) / math.radians(5)) + 1)
    for n in range(steps + 1):
        th = first + turn * n / steps
        if by_wall and _over_wall(here[0], here[1], th, size) > WALL_SLACK_IN:
            return False
        s, c = math.sin(th), math.cos(th)
        for x, y, big in near:
            dx, dy = x - here[0], y - here[1]
            past = max(abs(dx * s + dy * c) - length / 2.0, 0.0)
            beside = max(abs(dx * c - dy * s) - width / 2.0, 0.0)
            if math.hypot(past, beside) < big + 0.25:
                return False
    return True


def _route_cost(a, path, b):
    """A route's length, with ROUTE_TURN_IN for each time it stops to turn."""
    points = (a,) + tuple(path) + (b,)
    return sum(math.dist(p, q) for p, q in zip(points, points[1:])) + ROUTE_TURN_IN * len(path)


def _pull_tight(a, b, path, limit, clear, safe):
    """`path` pulled like a string: turning points that aren't needed are dropped, and the rest
    are nudged wherever that shortens it, every leg staying `clear` and every turn `safe`."""
    path = [(round(x, 1), round(y, 1)) for x, y in path]

    def holds(i, trial):
        """Whether `trial`, changed round index i, still has clear legs and safe turns there."""
        points = [a] + trial + [b]
        lo, hi = max(0, i - 1), min(len(points) - 1, i + 3)
        return all(clear(points[k], points[k + 1]) for k in range(lo, hi)) and \
            all(safe(*points[k - 1:k + 2]) for k in range(max(1, lo), min(len(points) - 1, hi + 1)))

    for step in (4.0, 2.0, 1.0, 0.5, 0.25):
        for _pass in range(12):
            changed = False
            i = 0
            while i < len(path):
                before = path[i - 1] if i else a
                after = path[i + 1] if i + 1 < len(path) else b
                if clear(before, after) and holds(i, path[:i] + path[i + 1:]):
                    del path[i]
                    changed = True
                    continue
                here = path[i]
                length = math.dist(before, here) + math.dist(here, after)
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                               (.7, .7), (.7, -.7), (-.7, .7), (-.7, -.7)):
                    p = (round(here[0] + dx * step, 1), round(here[1] + dy * step, 1))
                    shorter = math.dist(before, p) + math.dist(p, after)
                    if shorter < length - 0.02 and abs(p[0]) <= limit and abs(p[1]) <= limit \
                            and holds(i, path[:i] + [p] + path[i + 1:]):
                        path[i], here, length = p, p, shorter
                        changed = True
                i += 1
            if not changed:
                break
    return tuple(path)


def _grid_search(a, b, obstacles, room, clear, limit):
    """A* from a to b over a grid of points at least `room` from every obstacle's edge, then
    straightened. None if there is no way through."""
    step = ROUTE_GRID_IN
    n = int(limit // step)
    free = {(i, j) for i in range(-n, n + 1) for j in range(-n, n + 1)
            if all(math.hypot(i * step - o[0], j * step - o[1]) >= o[2] + room for o in obstacles)}
    at = lambda c: (c[0] * step, c[1] * step)

    def joins(p):       # the free points near an end that it can be driven to from
        near = sorted((c for c in free if math.dist(at(c), p) <= 30.0),
                      key=lambda c: math.dist(at(c), p))
        return [c for c in near if clear(p, at(c))][:12]

    starts, ends = joins(a), set(joins(b))
    if not starts or not ends:
        return None
    cost = {c: math.dist(a, at(c)) for c in starts}
    came = {c: None for c in starts}
    queue = [(cost[c] + math.dist(at(c), b), c) for c in starts]
    heapq.heapify(queue)
    done, best, best_total = set(), None, math.inf
    while queue:
        estimate, c = heapq.heappop(queue)
        if estimate >= best_total:
            break
        if c in done:
            continue
        done.add(c)
        if c in ends and cost[c] + math.dist(at(c), b) < best_total:
            best, best_total = c, cost[c] + math.dist(at(c), b)
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            d = (c[0] + di, c[1] + dj)
            if d not in free:
                continue
            g = cost[c] + step * math.hypot(di, dj)
            if g < cost.get(d, math.inf):
                cost[d], came[d] = g, c
                heapq.heappush(queue, (g + math.dist(at(d), b), d))
    if best is None:
        return None
    cells = []
    while best is not None:
        cells.append(at(best))
        best = came[best]
    points = [a] + cells[::-1] + [b]
    out, i = [], 0
    while i < len(points) - 1:      # as far along as can be driven in one straight leg
        j = next((j for j in range(len(points) - 1, i + 1, -1) if clear(points[i], points[j])),
                 i + 1)
        if j < len(points) - 1:
            out.append(points[j])
        i = j
    return tuple(out)


def _shortest_route(a, b, obstacles, room, clear, limit):
    """The shortest way from a to b made of straight legs `clear` allows, turning only at points
    on a ring round an obstacle, `room` from its edge -- a shortest path bends nowhere but against
    what it is going round. Each turn also costs ROUTE_TURN_IN. A* that only checks a leg once it
    is the most promising one left. None if there is no way."""
    spread = 1.0 / math.cos(math.pi / ROUTE_RING)   # so the straight hop between two points of
    points = []                                     # a ring doesn't cut inside it
    for ox, oy, big in obstacles:
        r = (big + room) * spread
        for n in range(ROUTE_RING):
            turn = 2 * math.pi * n / ROUTE_RING
            p = (round(ox + r * math.cos(turn), 1), round(oy + r * math.sin(turn), 1))
            if abs(p[0]) <= limit and abs(p[1]) <= limit and all(
                    math.hypot(p[0] - x, p[1] - y) >= size + room - 0.1
                    for x, y, size in obstacles):
                points.append(p)
    points += [a, b]
    first, last = len(points) - 2, len(points) - 1
    left = [math.dist(p, b) for p in points]
    queue = [(left[first], 0.0, first, None)]
    came, reached = {}, {}
    while queue:
        _estimate, cost, node, parent = heapq.heappop(queue)
        if node in came or (parent is not None and not clear(points[parent], points[node])):
            continue
        came[node] = parent
        if node == last:
            out = []
            node = came[node]
            while node != first:
                out.append(points[node])
                node = came[node]
            return tuple(out[::-1])
        here = points[node]
        for other, p in enumerate(points):
            if other in came:
                continue
            g = cost + math.dist(here, p) + (ROUTE_TURN_IN if other != last else 0.0)
            # worth keeping only if no cheaper offer for it is already known to be drivable
            if g < reached.get(other, math.inf):
                heapq.heappush(queue, (g + left[other], g, other, node))
    return None


def footprint_touches(frames, pins, front, back, width):
    """The pins the robot's outline reaches anywhere along `frames` [(t, x, y, heading, ...)]."""
    hit = []
    for px, py in pins:
        for f in frames:
            dx, dy, th = px - f[1], py - f[2], math.radians(f[3])
            along = dx * math.sin(th) + dy * math.cos(th)
            across = dx * math.cos(th) - dy * math.sin(th)
            past = max(along - front, -back - along, 0.0)
            if math.hypot(past, max(abs(across) - width / 2.0, 0.0)) < PIN_TOUCH_IN:
                hit.append((px, py))
                break
    return hit


WALL_PIN_AT = 68.0     # a pin this far out is one of the groups standing along a wall
WALL_GROUP_IN = 3.0    # ...with a white piece this far along the wall on each side of the pin


def pin_pieces(pin):
    """The spots a pin takes up. On a wall it is a group -- the pin with a piece either side of it
    along the wall (see tools/field.png) -- and all of it has to be kept off, not just the pin."""
    x, y = pin
    if abs(y) >= WALL_PIN_AT and abs(x) < WALL_PIN_AT:          # top or bottom wall
        return [(x - WALL_GROUP_IN, y), (x, y), (x + WALL_GROUP_IN, y)]
    if abs(x) >= WALL_PIN_AT and abs(y) < WALL_PIN_AT:          # left or right wall
        return [(x, y - WALL_GROUP_IN), (x, y), (x, y + WALL_GROUP_IN)]
    return [(x, y)]


def same_pin(p, q):
    return math.dist(p, q) < 0.5


def pin_is_destination(pin, b):
    """Whether a pin (or its wall group) is at the matchload or the goal of block `b`: the robot
    is going there, so it can't be kept off."""
    return any(math.dist(piece, end) <= PIN_END_IN for piece in pin_pieces(pin)
               for end in ((b["x"], b["y"]), (b["goalX"], b["goalY"])))


def chosen_pins(b):
    """The pins block `b` was told to avoid: those picked for it ("avoidList"), or all of them
    when none were ever picked."""
    picked = b.get("avoidList")
    if picked is None:
        return list(PINS)
    return [pin for pin in PINS if any(same_pin(pin, p) for p in picked)]


def matchload_pins(b):
    """What a Go to matchload has to keep off: every spot of every chosen pin, but for a pin (or
    wall group) at the matchload or the goal itself, which is what the robot is there for."""
    out = []
    for pin in chosen_pins(b):
        if not pin_is_destination(pin, b):
            out += pin_pieces(pin)
    return out


def pin_touches(b, pose, ctx=None, then=None):
    """The pins the simulated robot would still touch running Go to matchload `b` from `pose`.
    Planning round them does not promise it: turns sweep wide, drives curve, and the straight
    runs into the matchload and the goal can't be moved. Pins under the robot as it starts are
    not counted."""
    ctx = ctx or PLAN_CTX
    flat = matchload_blocks(b, pose, ctx, then)
    poses = []
    try:
        simulate(flat, tuple(pose), poses=poses)
    finally:
        Robot.recorder = None
    frames = [(0.0,) + p for seen in poses for p in seen]
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    pins = matchload_pins(b)
    under = footprint_touches([(0.0,) + tuple(pose)], pins, front, back, ctx["size"][1])
    hit = set(footprint_touches(frames, [p for p in pins if p not in under], front, back,
                                ctx["size"][1]))
    return [pin for pin in PINS if hit.intersection(pin_pieces(pin))]


TURN_ROOM_IN = 0.4          # spare between the spinning robot and the goal at the approach point
TURN_WALL_IN = 0.6          # ...and to a wall: drives end up to 0.8 in past their point


def approach_angle(goal, side, clr):
    """(degrees, distance): how far off square to `side` a Shoot at goal has to come in, and how
    far out from the goal its approach point is. 0 degrees wherever the robot has room to turn
    straight out from that side. On a side facing a wall the gap between goal and wall can be
    narrower than that takes, however it is placed: then the approach point is swung round the
    goal until there is room to spin there."""
    dx, dy = SIDE_DIR[side]
    half_diag = clr - GOAL_R - GOAL_PAD                     # (see goal_clearance)
    spin = half_diag + GOAL_R + TURN_ROOM_IN                # nearest it can spin to the goal
    lim = FIELD_IN / 2 - half_diag - TURN_WALL_IN
    # how far out along that direction a wall comes: a corner heads towards two of them
    wall = min((lim - g * math.copysign(1.0, d)) / abs(d) for g, d in zip(goal, (dx, dy)) if d)
    if wall >= spin:
        return 0.0, wall
    return math.degrees(math.acos(max(0.0, min(1.0, wall / spin)))), spin


def shoot_points(goal, side, standoff, clr, toward=None):
    """(pre, stand): `pre` is out on the chosen side of the goal, where the robot has room to turn
    and face it; `stand` is where it shoots from, `standoff` inches from the goal's centre,
    straight in from `pre`. Both are square to the side, except on a side too close to a wall
    (see approach_angle). Which way round it is angled then is the one nearer `toward`, the
    robot's position."""
    angle, room = approach_angle(goal, side, clr)
    pre_d = max(standoff + 8.0, clr + 2.0)
    if angle == 0.0:
        pre_d = max(min(pre_d, room), standoff + 2.0)
    else:
        pre_d = max(room, standoff + 2.0)
    dx, dy = SIDE_DIR[side]
    clamp = lambda v: max(-FIELD_LIMIT, min(FIELD_LIMIT, v))

    def points(turned):
        c, s = math.cos(math.radians(turned)), math.sin(math.radians(turned))
        ux, uy = dx * c - dy * s, dx * s + dy * c
        return ((clamp(goal[0] + ux * pre_d), clamp(goal[1] + uy * pre_d)),
                (clamp(goal[0] + ux * standoff), clamp(goal[1] + uy * standoff)))

    if angle == 0.0:
        return points(0.0)
    half_diag = clr - GOAL_R - GOAL_PAD

    def worse(pair):        # first keep clear of other goals there, then take the nearer way
        pre = pair[0]
        crowded = any(math.hypot(pre[0] - x, pre[1] - y) < half_diag + GOAL_R
                      for x, y, _c in GOALS if math.hypot(x - goal[0], y - goal[1]) > 1.0)
        return crowded, math.dist(pre, toward) if toward is not None else 0.0

    return min((points(angle), points(-angle)), key=worse)
# Robot functions: not movements of the chassis, but things the robot does at the
# spot it has reached. They get their own section in the window and a badge on
# the map at the pose where they happen.
FUNCTIONS = ["homeClawArm", "liftCombo", "liftToLevel", "claw", "homeLift", "shootToGoal", "autoGrabPin", "odomReset",
             "pinPickup", "liftWait", "stallReset", "driveStraight", "liftToAngle", "holdTurn",
             "clawArmToAngle", "holdPose"]
FUNCTION_COLORS = {k: "#d8d8d8" for k in FUNCTIONS}   # neutral: no colour per function


def _lift_names(collection):
    """Read scoring names in the same index order as the firmware's saved tuner config."""
    try:
        with open(os.path.join(HERE, "lift_tuning.json"), encoding="utf-8") as f:
            return [level["name"] for level in json.load(f)[collection]]
    except FileNotFoundError:
        with open(os.path.join(HERE, "..", "src", "lift_tuning.cpp"), encoding="utf-8") as f:
            return re.findall(rf't\.{collection}\[\d+\]\s*=\s*\{{"([^"]+)"', f.read())


def _levels_with_combo():
    """The lift levels that run a combo on arrival, or None if that can't be told."""
    try:
        with open(os.path.join(HERE, "lift_tuning.json"), encoding="utf-8") as f:
            return {level["name"] for level in json.load(f)["levels"] if level.get("combo", -1) >= 0}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return None


def _level_angles():
    """Lift level name -> its angle in degrees, or {} if that can't be told."""
    try:
        with open(os.path.join(HERE, "lift_tuning.json"), encoding="utf-8") as f:
            return {level["name"]: float(level["angle"]) for level in json.load(f)["levels"]}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {}


def _levels_with_drop():
    """The lift levels that have a drop position, or None if that can't be told."""
    try:
        with open(os.path.join(HERE, "lift_tuning.json"), encoding="utf-8") as f:
            return [level["name"] for level in json.load(f)["levels"] if level.get("drop", -1) >= 0]
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return None


LEGACY_LEVELS = ["GROUND", "LOW", "MID", "HIGH", "MAX", "PIN"]


LIFT_LEVELS = _lift_names("levels")
LIFT_COMBOS = _lift_names("combos")
DEFAULT_LIFT_LEVEL = next(iter(LIFT_LEVELS), "")
COMBO_LEVELS = _levels_with_combo()
DROP_LEVELS = _levels_with_drop()
LEVEL_ANGLES = _level_angles()


def _lift_limit():
    """The lift's forward limit in degrees (Lift Tuner)."""
    try:
        with open(os.path.join(HERE, "lift_tuning.json"), encoding="utf-8") as f:
            return float(json.load(f)["limit"])
    except (OSError, ValueError, KeyError, TypeError):
        return 1714.4


LIFT_LIMIT_DEG = _lift_limit()


def lift_angle(b):
    """A liftToAngle block's angle, kept within what the lift can reach."""
    return min(max(float(b.get("angle", 0.0)), 0.0), LIFT_LIMIT_DEG)
def arm_angle(b):
    """A clawArmToAngle block's angle: degrees from the arm's home stop, never below it."""
    return max(float(b.get("armAngle", 0.0)), 0.0)


PICKUP_RAISE_DEG = 280.0    # ClawAutoGrab::RAISE_DEG: how far pinPickup raises the lift
PICKUP_FROM_MAX_DEG = 20.0  # ...from no higher than this
CLAW_WHICH = ["CLAW"]     # the robot has one claw (older plans may still say BOTH / CLAW 1 / CLAW 2)
CLAW_STATES = ["ON", "OFF"]                   # ON = extended, OFF = retracted

DIRECTIONS = ["AUTO", "CW", "CCW"]
SIDES = ["LEFT", "RIGHT"]

# Every parameter, its default, and how it's edited: "num", "int", "bool",
# or a list of choices. Per kind, the parameters that movement actually
# takes (in lemlib's order), so the panel only shows what applies.
PARAM_SPEC = {
    "x": (0.0, "num"), "y": (0.0, "num"), "theta": (0.0, "num"),
    "timeout": (2000, "int"), "forwards": (True, "bool"),
    "direction": ("AUTO", DIRECTIONS), "side": ("LEFT", SIDES),
    "maxSpeed": (127, "num"), "minSpeed": (0, "num"), "earlyExitRange": (0.0, "num"),
    "lead": (0.6, "num"), "horizontalDrift": (0.0, "num"),
    "decelRange": (0.0, "num"), "decelSpeed": (40, "num"), "decelSteps": (1, "int"),
    "reach": (DEFAULT_ROBOT_IN / 2, "num"),     # goToPin: centre -> claw tip, inches
    "wallPin": (False, "bool"),                 # goToPin: face the pin, then drive straight through (no camera)
    "useVision": (True, "bool"),                 # legacy wire default; this robot has no pin camera
    "useIR": (True, "bool"),                    # goToPin: False = no IR sensor; claws shut on the timed grab
    "usePose": (False, "bool"),                 # goToPin: True = drive there with moveToPose (no camera steering)
    "ms": (500, "int"),
    "angle": (300.0, "num"),                    # liftToAngle: degrees up from the bottom
    "armAngle": (90.0, "num"),                   # clawArmToAngle: motor degrees from the arm's home stop
    "holdPosition": ("YES", ["YES", "NO"]),      # holdTurn: NO = the same turn without the correction
    "level": (DEFAULT_LIFT_LEVEL, LIFT_LEVELS), "position": ("LIFT", ["LIFT", "DROP"]),
    "combo": (next(iter(LIFT_COMBOS), ""), LIFT_COMBOS),
    "waitLift": ("YES", ["YES", "NO"]),
    "goalSide": ("BOTTOM", GOAL_SIDES),           # shootAtGoal: which side of the goal to shoot from
    "isPin": ("NO", ["NO", "YES"]),                 # shootAtGoal: YES = lift to Level1, then claw ON
    "drive": ("SMOOTH", ["SMOOTH", "STRAIGHT"]),    # shootAtGoal: flow round the goals / aim each leg
    "goalX": (0.0, "num"), "goalY": (0.0, "num"),  # goToMatchload: the goal (x, y are the matchload)
    "getPinFromIntake": (False, "bool"),          # True = no sensor: the intake feeds the claw
    "intakeWaitMs": (1000, "int"),                # ...running inward for this long
    "confirmMs": (500, "int"),                    # sensor: how long it waits to see the pin
    "stopIfNoPin": (False, "bool"),               # sensor: True = end the run if it never does
    "useSensor": (True, "bool"),                  # pinPickup: from the robot's pin sensor setting
    "waitRaise": (True, "bool"),                  # pinPickup: False = drive off while the lift rises
    "backupIn": (8.0, "num"),                     # sensor: backed away from the matchload before turning
    "lineUpIn": (10.0, "num"),                    # goToMatchload: the straight, squared-up run in
    "avoidPins": (False, "bool"),                 # goToMatchload: route round the pins on the field
    "backOffIn": (8.0, "num"),                    # goToMatchload: backed off the goal before the next move
    "smoothMotion": (True, "bool"),
    "contactIn": (0.0, "num"),                    # a strict drive (see strict_drives): stall this near = there               # goToMatchload / shootAtGoal: flow where it costs no aim
    "goalSpeed": (127, "num"),                    # goToMatchload: top speed from the pickup to the shot
    "cycles": (1, "int"),                         # goToMatchload: fetch and score this many times
    "goalTimeout": (0, "int"),                    # ms for each drive to the goal (0 = automatic)
    "matchTimeout": (0, "int"),                   # ms for each drive to the matchload (0 = automatic)
    "matchSpeed": (127, "num"),                   # goToMatchload: top speed on the way to the matchload
    "homeAsync": (False, "bool"),                 # goToMatchload: lower the lift while driving back
    "distance": (12.0, "num"),                    # driveStraight: how far (in)
    "stallMs": (150, "int"),                      # stallReset: stalled this long (ms) before it counts
    "stallRpm": (10.0, "num"),                    # stallReset: drive motors slower than this (rpm) = stalled
    "standoff": (10.0, "num"),                    # (old plans: robot centre to goal centre; now computed from push)
    "push": (GOAL_PRESS_IN, "num"),               # shootAtGoal: inches the front is driven past touching the goal
    "shootLevel": ("CURRENT", ["CURRENT"] + LIFT_LEVELS),
    "liftOnWay": ("NO", ["NO", "YES"]),             # shootAtGoal: start the lift as the drive starts
    "grab": ("ON", ["ON", "OFF"]),                 # autoGrabPin: the IR sensor closes the claws
    "clawWhich": ("CLAW", CLAW_WHICH), "clawState": ("ON", CLAW_STATES),
    # odomReset: which wall sensors to trust (they must face a bare wall), and the biggest correction
    # accepted (a reading further from odometry than this is treated as an obstacle and ignored). The robot
    # has two wall sensors, BACK and LEFT (DISTANCE_BACK / DISTANCE_LEFT on the brain); the heading stays the IMU's.
    "odomBack": ("YES", ["YES", "NO"]), "odomLeft": ("YES", ["YES", "NO"]),
    "maxCorrection": (4.0, "num"),
}
KIND_PARAMS = {
    "turnToHeading": ["theta", "timeout", "direction", "maxSpeed", "minSpeed", "earlyExitRange"],
    "turnToPoint": ["x", "y", "timeout", "forwards", "direction", "maxSpeed", "minSpeed",
                    "earlyExitRange"],
    # swingToHeading has no forwards in lemlib: here it only decides which side
    # is locked (a backward swing locks the other one) and is not exported
    "swingToHeading": ["theta", "side", "timeout", "forwards", "direction", "maxSpeed",
                       "minSpeed", "earlyExitRange"],
    "swingToPoint": ["x", "y", "side", "timeout", "forwards", "direction", "maxSpeed",
                     "minSpeed", "earlyExitRange"],
    # decelRange > 0: slow to decelSpeed over the last decelRange inches. decelSteps 1 = one
    # step down (moveToPointDecel); 2+ = a ramp of that many stages (moveToPointSmooth)
    "moveToPoint": ["x", "y", "timeout", "forwards", "maxSpeed", "minSpeed", "earlyExitRange",
                    "decelRange", "decelSpeed", "decelSteps"],
    "moveToPose": ["x", "y", "theta", "timeout", "forwards", "horizontalDrift", "lead",
                   "maxSpeed", "minSpeed", "earlyExitRange"],
    "wait": ["ms"],
    "setPose": ["x", "y", "theta"],
    "waitUntilDone": [],
    "liftCombo": ["combo", "waitLift"],
    "liftToLevel": ["level", "position", "waitLift", "timeout"],
    "claw": ["clawWhich", "clawState"],
    "liftToAngle": ["angle", "waitLift", "timeout"],
    "clawArmToAngle": ["armAngle", "waitLift", "timeout"],
    # turn in place to theta, correcting forward / backward creep (brain: turnHold)
    "holdTurn": ["theta", "holdPosition", "maxSpeed", "timeout"],
    # hold the pose the robot has when this block starts: pushed off it, drive back and face the same way
    # again, for `timeout` ms (0 = until the autonomous period ends). Put it last. (brain: holdPosition)
    "holdPose": ["maxSpeed", "timeout"],
    "homeLift": ["waitLift"],
    "homeClawArm": [],
    # fetch the pin at (x, y): open claws, lift to `level` while driving, close claws as soon as the
    # IR sensor sees the pin (or on arrival if it never does).
    # The claw tip -- `reach` inches ahead of the robot's centre -- ends on the pin, and the last
    # decelRange inches are driven at decelSpeed.
    "goToPin": ["x", "y", "level", "timeout", "forwards", "maxSpeed", "reach", "decelRange",
                "decelSpeed", "earlyExitRange", "wallPin", "useVision", "useIR", "usePose"],
    # drop at whatever level the lift is at when it runs (GROUND: just opens the claws)
    "shootToGoal": ["timeout"],
    # the IR sensor closes the claws by itself whenever it sees a pin (pinAutoGrabEnable)
    "autoGrabPin": ["grab"],
    # take the pin at the matchload (the claw sensor, the intake for a set time, or just closing the
    # claw), then raise 280 deg
    "pinPickup": ["getPinFromIntake", "useSensor", "stopIfNoPin", "waitRaise", "ms"],
    # wait for a lift level started async, without sending it again (that would replay its combo)
    "liftWait": ["timeout"],
    # square up to the matchload at (x, y), take the pin, score it on the goal at (goalX, goalY)
    "goToMatchload": ["matchTimeout", "goalTimeout", "x", "y", "goalX", "goalY", "goalSide", "cycles", "getPinFromIntake", "intakeWaitMs",
                      "confirmMs", "stopIfNoPin", "avoidPins", "forwards", "lineUpIn",
                      "backupIn", "backOffIn", "smoothMotion", "matchSpeed", "goalSpeed",
                      "homeAsync", "level", "waitLift", "minSpeed",
                      "maxSpeed", "push", "timeout"],
    # correct x/y from the wall distance (VL53L0X front / left / right); heading stays the IMU's
    "odomReset": ["odomBack", "odomLeft", "maxCorrection"],
    # drive to (x, y) on odometry (forwards / backwards) at maxSpeed, slowing to minSpeed near it, and on at
    # minSpeed until the drive stalls against the wall; push on a moment to square up, then call that spot
    # (x, y, theta): the odometry is reset to the pose typed or placed here. No stall within the timeout (or one
    # too far from (x, y)): the pose is left alone (brain: driveUntilStall in functions.cpp)
    "stallReset": ["x", "y", "theta", "forwards", "maxSpeed", "minSpeed", "stallMs", "stallRpm", "timeout"],
    # so many inches forwards / backwards, holding the heading it starts with (brain: driveStraight)
    "driveStraight": ["distance", "forwards", "maxSpeed", "timeout"],
    # tap a goal, pick the side it is shot from: drives round the other goals, in to `standoff`
    # inches from this one, faces it, raises the lift to shootLevel and drops
    # earlyExitRange: on a SMOOTH drive, how far (in) from each point on the way round the goals the
    # robot is allowed to hand over to the next leg without stopping (0 = stop on every point)
    "shootAtGoal": ["goalTimeout", "x", "y", "goalSide", "push", "drive", "earlyExitRange", "isPin", "shootLevel",
                    "liftOnWay", "smoothMotion", "timeout"],
}
# goToPin's three on/off options, shown together in one box in the window (ticked = on)
PIN_OPTION_LABELS = {"useVision": "vision sensor", "useIR": "claw distance sensor",
                     "usePose": "drive with moveToPose"}


def bool_label(name, value):
    """The text of a yes/no parameter's checkbox: it follows the value."""
    if name in ("getPinFromIntake", "avoidPins", "stopIfNoPin", "smoothMotion", "homeAsync"):
        return "on" if value else "off"
    if name == "useSensor":
        return "use the claw sensor" if value else "no sensor"
    if name == "wallPin":
        return "wall pin: face it, straight through" if value else "no wall"
    # the pin options are ticked = on; their text stays put so a box reads the same either way
    if name in PIN_OPTION_LABELS:
        return PIN_OPTION_LABELS[name]
    return "forwards" if value else "backwards"


GO_TO_PIN_EXIT = 2.0       # goToPin's early exit range when none is given (what the robot always used)
HAS_POINT = {"turnToPoint", "swingToPoint", "moveToPoint", "moveToPose", "setPose", "goToPin", "stallReset"}
HAS_HEADING = {"turnToHeading", "swingToHeading", "moveToPose", "setPose", "stallReset", "holdTurn"}
# blocks that tell the robot where it is (the route goes on from the pose they set)
POSE_SETTERS = ("setPose", "stallReset")
STALL_RESET_SPEED = 60     # stallReset: its top speed on the way to the wall ...
STALL_RESET_MIN = 30       # ... and what it meets the wall (and pushes) with


def new_block(kind, **overrides):
    b = {"kind": kind}
    for name in KIND_PARAMS[kind]:
        b[name] = PARAM_SPEC[name][0]
    if kind == "goToPin":       # a pin is fetched at the PIN lift level, with time to drive there
        b["timeout"] = 3000
        b["decelRange"], b["decelSpeed"] = 10.0, 40
        if "PIN" in LIFT_LEVELS:
            b["level"] = "PIN"
        b["earlyExitRange"] = GO_TO_PIN_EXIT     # the hand-over between its cruise and approach
    if kind == "goToMatchload":
        b["waitLift"] = "NO"            # async: the lift goes up on the way to the goal
        if DROP_LEVELS:
            b["level"] = DROP_LEVELS[0]     # one that can be dropped from
    if kind == "driveStraight":
        b["maxSpeed"], b["timeout"] = 80, 1500
    if kind == "stallReset":
        b["maxSpeed"], b["minSpeed"] = STALL_RESET_SPEED, STALL_RESET_MIN
    if kind == "holdPose":
        b["timeout"] = 0                # until the autonomous period ends
    if kind == "shootAtGoal":   # starts at what the window's path spacing gave before this was a setting
        b["earlyExitRange"] = float(PLAN_CTX["exit"])
    b.update(overrides)
    if kind == "odomReset":     # plans saved when there was a right sensor, a heading fix or a front sensor
        b.pop("odomRight", None)
        b.pop("odomHeading", None)
        if "odomFront" in b:    # plans saved before the front sensor became the back sensor
            b["odomBack"] = b.pop("odomFront")
    return b


def fmt(v):
    return f"{v:.2f}" if isinstance(v, float) else str(v)


def level_index(b):
    """Index of the block's lift level in the robot's table (0 if it's gone)."""
    name = b["level"]
    if name in LIFT_LEVELS:
        return LIFT_LEVELS.index(name)
    if name in LEGACY_LEVELS and LEGACY_LEVELS.index(name) < len(LIFT_LEVELS):
        return LEGACY_LEVELS.index(name)
    raise ValueError(f"Unknown lift tuner level: {name}")


def block_code(b):
    """The C++ line(s) this block becomes -- same shape as the brain's
    formatStepCode(), so the export matches the on-screen preview."""
    k = b["kind"]
    if k == "wait":
        return f"pros::delay({int(b['ms'])});"
    if k == "waitUntilDone":
        # NOT chassis.waitUntilDone(): lemlib only ends that wait when a motion
        # *finishes*, so one reached before any motion has run never returns
        # and the rest of the routine is skipped.
        return "while (chassis.isInMotion()) pros::delay(10);"
    if k == "setPose":
        return f"chassis.setPose({b['x']:.2f}, {b['y']:.2f}, {b['theta']:.2f});"
    if k == "stallReset":
        return (f"driveUntilStall({b['x']:.2f}, {b['y']:.2f}, {b['theta']:.2f}, "
                f"{'true' if b.get('forwards', True) else 'false'}, {b['maxSpeed']:.0f}, {int(b['timeout'])}, "
                f"{b.get('minSpeed', STALL_RESET_MIN):.0f}, {int(b.get('stallMs', 150))}, "
                f"{b.get('stallRpm', 10.0):g});")
    if k == "driveStraight":
        inches = abs(b["distance"]) * (1 if b.get("forwards", True) else -1)
        return f"driveStraight({inches:.2f}, {int(b['timeout'])}, {b['maxSpeed']:.0f});"
    if k == "liftCombo":
        asynchronous = "false" if b["waitLift"] == "YES" else "true"
        return f"liftRunCombo({LIFT_COMBOS.index(b['combo'])}, {asynchronous});"
    if k == "liftToLevel":
        drop = "true" if b["position"] == "DROP" else "false"
        asynchronous = "false" if b["waitLift"] == "YES" else "true"
        return f"liftRunLevel({level_index(b)}, {drop}, {asynchronous}, {int(b['timeout'])});"
    if k == "holdTurn":
        hold = "true" if b.get("holdPosition", "YES") == "YES" else "false"
        return f"turnHold({b['theta']:.2f}, {int(b['timeout'])}, {b['maxSpeed']:.0f}, {hold});"
    if k == "holdPose":
        return f"holdPosition({int(b['timeout'])}, {b['maxSpeed']:.0f});"
    if k == "liftToAngle":
        asynchronous = "false" if b["waitLift"] == "YES" else "true"
        return f"liftRunAngle({lift_angle(b):.1f}, {asynchronous}, {int(b['timeout'])});"
    if k == "clawArmToAngle":
        asynchronous = "false" if b["waitLift"] == "YES" else "true"
        return f"clawArmRunAngle({arm_angle(b):.1f}, {asynchronous}, {int(b['timeout'])});"
    if k == "claw":
        return "setClawPiston(true);" if b["clawState"] == "ON" else "setClawPiston(false);"
    if k == "homeLift":
        return "homeLift(true);" if b.get("waitLift", "YES") == "YES" else "liftHomeAsync();"
    if k == "homeClawArm":
        return "homeLiftArm(nullptr, true);"
    if k == "shootAtGoal":      # (shown while it is placed; Apply turns it into the blocks below)
        return (f"// shoot at goal ({b['x']:g}, {b['y']:g}) from its {b['goalSide']}: drive round the "
                f"other goals, push {b['push']:g} in, face it, "
                + (f"lift to {pin_level()}, then claw ON (open)" if b.get("isPin") == "YES"
                   else f"{b['shootLevel']}, shootToGoal")
                + (", lift raised on the way" if b.get("liftOnWay") == "YES"
                   and not lift_on_way_problem(b) else "")
                + (", claw at the back: reverse in" if claw_end() == "back" else ""))
    if k == "shootToGoal":
        return f"shootToGoal({int(b['timeout'])});"
    if k == "pinPickup":        # no pin: leave the routine, never go on to score without it
        fed = "true" if b["getPinFromIntake"] else "false"
        sensor, stop = ("true" if b[n] else "false" for n in ("useSensor", "stopIfNoPin"))
        raising = "" if b.get("waitRaise", True) else ", false"     # only written when not waiting
        return f"if (!pinPickup({fed}, {int(b['ms'])}, {sensor}, {stop}{raising})) return;"
    if k == "liftWait":
        return f"liftWaitDone({int(b['timeout'])});"      # late: carry on, don't end the run
    if k == "goToMatchload":    # (shown while it is placed)
        return (f"// go to matchload ({b['x']:g}, {b['y']:g}), "
                + (f"{cycle_count(b)} cycles, " if cycle_count(b) > 1 else "")
                + ("fed by the intake" if b["getPinFromIntake"]
                   else "take the pin with the claw" if not PLAN_CTX.get("pinSensor", True)
                   else "sensor: stop if no pin" if b["stopIfNoPin"] else "sensor")
                + f", score on ({b['goalX']:g}, {b['goalY']:g}) at {b['level']}")
    if k == "autoGrabPin":
        return f"pinAutoGrabEnable({'true' if b['grab'] == 'ON' else 'false'});"
    if k == "odomReset":
        flag = lambda n: "true" if b.get(n, "YES") == "YES" else "false"
        return f"odomReset({flag('odomBack')}, {flag('odomLeft')}, {b.get('maxCorrection', 4.0):.1f});"
    fwd = "true" if b.get("forwards", True) else "false"
    if k == "goToPin":
        # the trailing wallPin, useVision, useIR arguments are only written when one of them
        # is not the default, so plans that use the defaults export exactly as they always did
        tf = lambda v: "true" if v else "false"
        wall, vis, ir = bool(b.get("wallPin")), b.get("useVision", True), pin_uses_sensor(b)
        pose = bool(b.get("usePose"))
        early = float(b.get("earlyExitRange", GO_TO_PIN_EXIT))
        args = [tf(wall), tf(vis), tf(ir), tf(pose), f"{early:.2f}"]
        tail = ""
        if abs(early - GO_TO_PIN_EXIT) > 1e-6:
            tail = ", " + ", ".join(args)
        elif pose:
            tail = ", " + ", ".join(args[:4])
        elif wall or not vis or not ir:
            tail = ", " + ", ".join(args[:3])
        return (f"goToPin({b['x']:.2f}, {b['y']:.2f}, {level_index(b)}, {int(b['timeout'])}, "
                f"{b['maxSpeed']:.0f}, {fwd}, {b.get('reach', 0.0):.2f}, "
                f"{b.get('decelRange', 0.0):.2f}, {b.get('decelSpeed', 40):.0f}{tail});")
    opts = []
    if k in ("turnToPoint", "swingToPoint", "moveToPoint", "moveToPose"):
        opts.append(f".forwards = {fwd}")
    if k in ("turnToHeading", "turnToPoint", "swingToHeading", "swingToPoint"):
        opts.append(f".direction = lemlib::AngularDirection::{DIR_ENUM[b['direction']]}")
    if k == "moveToPose":
        opts.append(f".horizontalDrift = {b['horizontalDrift']:.2f}")
        opts.append(f".lead = {b['lead']:.2f}")
    opts.append(f".maxSpeed = {b['maxSpeed']:.0f}")
    opts.append(f".minSpeed = {b['minSpeed']:.0f}")
    opts.append(f".earlyExitRange = {b['earlyExitRange']:.2f}")
    o = "{" + ", ".join(opts) + "}"
    t = int(b["timeout"])
    side = f"lemlib::DriveSide::{b.get('side', 'LEFT')}"
    if k == "turnToHeading":
        return f"chassis.turnToHeading({b['theta']:.2f}, {t}, {o});"
    if k == "turnToPoint":
        return f"chassis.turnToPoint({b['x']:.2f}, {b['y']:.2f}, {t}, {o});"
    if k == "swingToHeading":
        # functions.cpp's swing (stops on the heading), not lemlib's chassis.swingToHeading
        return f"swingToHeading({b['theta']:.2f}, {side}, {t}, {o});"
    if k == "swingToPoint":
        return f"swingToPoint({b['x']:.2f}, {b['y']:.2f}, {side}, {t}, {o});"
    if k == "moveToPoint":
        if b.get("strict"):     # Go to matchload / Shoot at goal: keeps going until it is there
            return (f"moveToPointStrict({b['x']:.2f}, {b['y']:.2f}, {t}, {o}, "
                    f"{float(b.get('contactIn', 0.0)):.1f});")
        if b.get("decelRange", 0) > 0 and b.get("decelSteps", 1) >= 2:
            return (f"moveToPointSmooth({b['x']:.2f}, {b['y']:.2f}, {t}, {o}, "
                    f"{b['decelRange']:.2f}, {b['decelSpeed']:.0f}, true, "
                    f"{min(8, int(b['decelSteps']))});")
        if b.get("decelRange", 0) > 0:
            return (f"moveToPointDecel({b['x']:.2f}, {b['y']:.2f}, {t}, {o}, "
                    f"{b['decelRange']:.2f}, {b['decelSpeed']:.0f});")
        return f"chassis.moveToPoint({b['x']:.2f}, {b['y']:.2f}, {t}, {o});"
    if k == "moveToPose":
        return f"chassis.moveToPose({b['x']:.2f}, {b['y']:.2f}, {b['theta']:.2f}, {t}, {o});"
    return f"// unknown block {k}"


DIR_ENUM = {"AUTO": "AUTO", "CW": "CW_CLOCKWISE", "CCW": "CCW_COUNTERCLOCKWISE"}


# One small symbol per kind of block, so the list can be read at a glance: arrows drive, circular
# arrows turn, the rest are what the robot does where it stops.
KIND_GLYPH = {"moveToPoint": "→", "moveToPose": "↝", "turnToHeading": "↻", "turnToPoint": "↻",
              "swingToHeading": "↷", "swingToPoint": "↷", "wait": "⏱", "setPose": "◎",
              "waitUntilDone": "·", "liftToLevel": "⇧", "claw": "◐", "homeLift": "⌂",
              "goToPin": "●", "pinPickup": "●", "liftWait": "◌", "goToMatchload": "✦", "shootToGoal": "✦", "autoGrabPin": "◉", "shootAtGoal": "✦",
              "odomReset": "⌖", "stallReset": "⇥", "driveStraight": "↑", "liftToAngle": "⇧", "holdTurn": "↻",
              "clawArmToAngle": "∠", "holdPose": "⚓"}
ROW_COLORS = {"drive": "#e8eaf0", "func": "#9db4ff", "quiet": "#6b7280"}


def row_color(kind):
    if kind == "waitUntilDone":
        return ROW_COLORS["quiet"]
    return ROW_COLORS["drive"] if kind in MOTIONS or kind in ("wait",) + POSE_SETTERS \
        else ROW_COLORS["func"]


def _levels_text(b):
    levels = [cycle_level(b, n) for n in range(cycle_count(b))]
    return levels[0] if len(set(levels)) == 1 else ">".join(levels)


def block_summary(b):
    k = b["kind"]
    if k == "wait":
        return f"wait {int(b['ms'])} ms"
    if k == "waitUntilDone":
        return "waitUntilDone"
    if k == "setPose":
        return f"setPose ({b['x']:.1f}, {b['y']:.1f}) hdg {b['theta']:.1f}"
    if k == "stallReset":
        return (f"stallReset to wall -> ({b['x']:.1f}, {b['y']:.1f}) hdg {b['theta']:.1f}"
                + ("" if b.get("forwards", True) else " BWD")
                + f" speed {b['maxSpeed']:g}>{b.get('minSpeed', STALL_RESET_MIN):g}"
                + f" stall<{b.get('stallRpm', 10.0):g}rpm/{int(b.get('stallMs', 150))}ms {int(b['timeout'])}ms")
    if k == "driveStraight":
        return (f"driveStraight {abs(b['distance']):g} in" + ("" if b.get("forwards", True) else " BWD")
                + f" speed {b['maxSpeed']:g} {int(b['timeout'])}ms")
    if k in ("liftCombo", "liftToLevel"):
        action = b["combo"] if k == "liftCombo" else f"{b['level']} {b['position']}"
        return f"{k} {action}" + (" (async)" if b["waitLift"] == "NO" else "")
    if k == "holdTurn":
        return (f"holdTurn to {b['theta']:g}" + ("" if b.get("holdPosition", "YES") == "YES" else " (hold off)")
                + f" speed {b['maxSpeed']:g} {int(b['timeout'])}ms")
    if k == "holdPose":
        return (f"holdPosition speed {b['maxSpeed']:g} "
                + (f"{int(b['timeout'])}ms" if int(b["timeout"]) > 0 else "until the auton ends"))
    if k == "liftToAngle":
        return f"liftToAngle {lift_angle(b):g} deg" + (" (async)" if b["waitLift"] == "NO" else "")
    if k == "clawArmToAngle":
        return f"clawArmToAngle {arm_angle(b):g} deg" + (" (async)" if b["waitLift"] == "NO" else "")
    if k == "claw":
        return f"claw {b['clawState']}"
    if k == "homeLift":
        return k + (" (async)" if b.get("waitLift") == "NO" else "")
    if k == "homeClawArm":
        return k
    if k == "shootToGoal":
        return "shootToGoal (drop at current level, then open claw)"
    if k == "autoGrabPin":
        return f"autoGrabPin {b['grab']}"
    if k == "odomReset":
        used = "".join(c for c, n in (("B", "odomBack"), ("L", "odomLeft")) if b.get(n, "YES") == "YES")
        return f"odomReset {used or '-'} (max {b.get('maxCorrection', 4.0):g} in)"
    if k == "pinPickup":
        how = ("intake" if b["getPinFromIntake"] else "no sensor" if not b["useSensor"]
               else "sensor, stop if none" if b["stopIfNoPin"] else "sensor")
        return (f"pinPickup {how} {int(b['ms'])} ms"
                + ("" if b.get("waitRaise", True) else ", leave at once"))
    if k == "liftWait":
        return "wait for the lift"
    if k == "goToMatchload":
        return ((f"x{cycle_count(b)} " if cycle_count(b) > 1 else "")
                + f"goToMatchload ({b['x']:.1f}, {b['y']:.1f}) > ({b['goalX']:g}, {b['goalY']:g}) "
                f"{b['goalSide']} {_levels_text(b)}" + (" INTAKE" if b["getPinFromIntake"] else "")
                + (" lift-async" if b["waitLift"] == "NO" else "")
                + (" avoid-pins" if b.get("avoidPins") else ""))
    if k == "shootAtGoal":
        return (f"shootAtGoal ({b['x']:g}, {b['y']:g}) {b['goalSide']} {b['drive']}"
                + (" PIN" if b.get("isPin") == "YES" else "")
                + (" lift-on-way" if b.get("liftOnWay") == "YES" else ""))
    if k == "goToPin":
        return (f"goToPin ({b['x']:.1f}, {b['y']:.1f}) lift {b['level']}"
                + ("" if b.get("forwards", True) else " BWD") + (" WALL" if b.get("wallPin") else "")
                + ("" if b.get("useVision", True) else " noVIS")
                + ("" if pin_uses_sensor(b) else " noIR")
                + (" POSE" if b.get("usePose") else "")
                + ("" if abs(b.get("earlyExitRange", GO_TO_PIN_EXIT) - GO_TO_PIN_EXIT) < 1e-6
                   else f" exit {b['earlyExitRange']:g}")
                + f" {int(b['timeout'])}ms")
    parts = []
    if k in HAS_POINT:
        parts.append(f"({b['x']:.1f}, {b['y']:.1f})")
    if k in HAS_HEADING:
        parts.append(f"hdg {b['theta']:.1f}")
    if "side" in b:
        parts.append(b["side"])
    if "forwards" in b and not b["forwards"]:
        parts.append("BWD")
    parts.append(f"{int(b['timeout'])}ms")
    return f"{k} " + " ".join(parts)


def block_to_plan_add(b):
    """'PLAN ADD k x y th t fwd dir side max min exit lead drift' for the brain."""
    k = KINDS.index(b["kind"])
    t = int(b["ms"]) if b["kind"] == "wait" else int(b.get("timeout", 0))
    if b["kind"] == "liftCombo":
        return f"PLAN ADD {k} 0 0 0 0 1 {LIFT_COMBOS.index(b['combo'])} {int(b['waitLift'] == 'NO')} 0 0 0 0 0"
    if b["kind"] == "liftToLevel":      # dirIdx = level, sideIdx = 0 wait / 1 don't
        # ...and the last field (drift) is 1 for the DROP angle, 0 for the LIFT angle
        return "PLAN ADD {} 0 0 0 {} 1 {} {} 127 0 0 0.6 {}".format(
            k, t, level_index(b), 0 if b["waitLift"] == "YES" else 1,
            1 if b["position"] == "DROP" else 0)
    if b["kind"] == "holdTurn":         # sideIdx 0 = hold position, 1 = just turn
        return "PLAN ADD {} 0 0 {:.2f} {} 1 0 {} {:.1f} 0 0 0.6 0".format(
            k, b["theta"], t, 0 if b.get("holdPosition", "YES") == "YES" else 1, b.get("maxSpeed", 127))
    if b["kind"] == "holdPose":         # timeout 0 = until stopped / the auton ends
        return "PLAN ADD {} 0 0 0 {} 1 0 0 {:.1f} 0 0 0.6 0".format(k, t, b.get("maxSpeed", 127))
    if b["kind"] == "liftToAngle":      # the heading slot = the degrees, sideIdx = 0 wait / 1 don't
        return "PLAN ADD {} 0 0 {:.1f} {} 1 0 {} 127 0 0 0.6 0".format(
            k, lift_angle(b), t, 0 if b["waitLift"] == "YES" else 1)
    if b["kind"] == "clawArmToAngle":   # as liftToAngle: heading slot = degrees, sideIdx = 0 wait / 1 don't
        return "PLAN ADD {} 0 0 {:.1f} {} 1 0 {} 127 0 0 0.6 0".format(
            k, arm_angle(b), t, 0 if b["waitLift"] == "YES" else 1)
    if b["kind"] == "claw":             # dirIdx = which claw, sideIdx = 0 extend / 1 retract
        return "PLAN ADD {} 0 0 0 0 1 {} {} 127 0 0 0.6 0".format(
            k, (CLAW_WHICH.index(b["clawWhich"]) if b["clawWhich"] in CLAW_WHICH else 0), CLAW_STATES.index(b["clawState"]))
    if b["kind"] == "autoGrabPin":      # sideIdx = 0 on / 1 off
        return "PLAN ADD {} 0 0 0 0 1 0 {} 127 0 0 0.6 0".format(k, 0 if b["grab"] == "ON" else 1)
    if b["kind"] == "odomReset":        # dirIdx = sensor mask (1 back, 2 left), exit = max correction
        mask = sum(bit for bit, n in ((1, "odomBack"), (2, "odomLeft")) if b.get(n, "YES") == "YES")
        return "PLAN ADD {} 0 0 0 0 1 {} 1 127 0 {:.2f} 0.6 0".format(      # side slot 1: heading left alone
            k, mask, b.get("maxCorrection", 4.0))
    if b["kind"] == "pinPickup":        # timeout slot = wait ms; sideIdx bits: 1 intake,
        bits = ((1 if b["getPinFromIntake"] else 0) | (0 if b["useSensor"] else 2)     # 2 no
                | (4 if b["stopIfNoPin"] else 0)                            # sensor, 4 stop if none,
                | (0 if b.get("waitRaise", True) else 8))                   # 8 don't wait the raise
        return "PLAN ADD {} 0 0 0 {} 1 0 {} 127 0 0 0.6 0".format(k, int(b["ms"]), bits)
    if b["kind"] == "liftWait":
        return "PLAN ADD {} 0 0 0 {} 1 0 0 127 0 0 0.6 0".format(k, t)
    if b["kind"] == "stallReset":       # x y th = the pose it drives to and is reset to; max .. min speed;
        # exit = how long it must stay stalled (ms), drift = the stall rpm
        return "PLAN ADD {} {:.2f} {:.2f} {:.2f} {} {} 0 0 {:.1f} {:.1f} {} 0.6 {:.1f}".format(
            k, b["x"], b["y"], b["theta"], t, 1 if b.get("forwards", True) else 0,
            b.get("maxSpeed", STALL_RESET_SPEED), b.get("minSpeed", STALL_RESET_MIN),
            int(b.get("stallMs", 150)), b.get("stallRpm", 10.0))
    if b["kind"] == "driveStraight":    # the heading slot = the inches
        return "PLAN ADD {} 0 0 {:.2f} {} {} 0 0 {:.1f} 0 0 0.6 0".format(
            k, abs(b["distance"]), t, 1 if b.get("forwards", True) else 0, b.get("maxSpeed", 80))
    if b["kind"] == "shootToGoal":      # only the timeout matters
        return "PLAN ADD {} 0 0 0 {} 1 0 0 127 0 0 0.6 0".format(k, t)
    if b["kind"] == "goToPin":          # dirIdx = lift level; the rest as a moveToPoint
        # exit = reach (centre -> claw tip), lead = decelSpeed, drift = decelRange
        # (the side slot is a bit mask: 1 = wallPin (square to the nearest wall first),
        #  2 = the vision sensor is off, 4 = the IR sensor is off, 8 = drive with moveToPose;
        #  0 = the defaults)
        flags = ((1 if b.get("wallPin") else 0) | (0 if b.get("useVision", True) else 2)
                 | (0 if pin_uses_sensor(b) else 4) | (8 if b.get("usePose") else 0))
        # (the minSpeed slot, unused by a pin drive, carries earlyExitRange)
        return "PLAN ADD {} {:.2f} {:.2f} 0 {} {} {} {} {:.1f} {:.2f} {:.2f} {:.1f} {:.2f}".format(
            k, b["x"], b["y"], t, 1 if b.get("forwards", True) else 0, level_index(b),
            flags,
            b.get("maxSpeed", 127), b.get("earlyExitRange", GO_TO_PIN_EXIT), b.get("reach", 0.0),
            b.get("decelSpeed", 40),
            b.get("decelRange", 0.0))
    lead, drift = b.get("lead", 0.6), b.get("horizontalDrift", 0.0)
    if b["kind"] == "moveToPoint":      # the brain reads the slow-down from these two fields
        lead, drift = b.get("decelSpeed", 40), b.get("decelRange", 0.0)
    side_field = SIDES.index(b.get("side", "LEFT"))
    if b["kind"] == "homeLift":         # 1 = carry on while it comes down
        side_field = 0 if b.get("waitLift", "YES") == "YES" else 1
    if b["kind"] == "moveToPoint" and b.get("decelSteps", 1) >= 2:
        side_field = min(8, int(b["decelSteps"]))   # 2+ = ramp stages (brain: moveToPointSmooth)
    if b["kind"] == "moveToPoint" and b.get("strict"):
        # a moveToPoint has no direction or heading: dir 1 = strict, the heading slot = contactIn
        return ("PLAN ADD {} {:.2f} {:.2f} {:.2f} {} {} 1 0 {:.1f} {:.1f} {:.2f} 0 0"
                .format(k, b["x"], b["y"], float(b.get("contactIn", 0.0)), t,
                        1 if b.get("forwards", True) else 0, b.get("maxSpeed", 127),
                        b.get("minSpeed", 0), b.get("earlyExitRange", 0.0)))
    dir_field = DIRECTIONS.index(b.get("direction", "AUTO"))
    return ("PLAN ADD {} {:.2f} {:.2f} {:.2f} {} {} {} {} {:.1f} {:.1f} {:.2f} {:.2f} {:.2f}"
            .format(k, b.get("x", 0.0), b.get("y", 0.0), b.get("theta", 0.0), t,
                    1 if b.get("forwards", True) else 0,
                    dir_field,
                    side_field,
                    b.get("maxSpeed", 127), b.get("minSpeed", 0), b.get("earlyExitRange", 0.0),
                    lead, drift))


def catmull_rom(points, samples_per_leg=24):
    """Smooth curve through every point (Catmull-Rom, the curve
    path.jerryio draws through its control points). Returns a dense
    polyline; endpoints are duplicated so the curve starts and ends
    exactly on the first and last control point."""
    if len(points) < 3:
        return [tuple(p) for p in points]
    pts = [points[0]] + [tuple(p) for p in points] + [points[-1]]
    out = []
    for i in range(len(pts) - 3):
        (x0, y0), (x1, y1), (x2, y2), (x3, y3) = pts[i:i + 4]
        n = max(6, min(60, samples_per_leg))
        for s in range(n):
            t = s / n
            t2, t3 = t * t, t * t * t
            out.append((
                0.5 * ((2 * x1) + (-x0 + x2) * t + (2 * x0 - 5 * x1 + 4 * x2 - x3) * t2
                       + (-x0 + 3 * x1 - 3 * x2 + x3) * t3),
                0.5 * ((2 * y1) + (-y0 + y2) * t + (2 * y0 - 5 * y1 + 4 * y2 - y3) * t2
                       + (-y0 + 3 * y1 - 3 * y2 + y3) * t3)))
    out.append(tuple(points[-1]))
    return out


CURVE, STRAIGHT = "curve", "straight"


def path_points(waypoints, spacing, smooth=True, legs=None):
    """The route through the drawn control points, as (x, y, stop) --
    stop marking the points the robot should actually arrive on rather
    than flow through.

    A point is either CURVE or STRAIGHT (left / right click on the map).
    Runs of neighbouring curve points are splined together; any leg that
    touches a straight point stays a straight line, and the robot stops
    where a curve meets a straight leg, because the two don't share a
    tangent there.

    If `legs` is a list, it is filled with one flag per returned point after
    the first: True when the leg that ends at that point is a straight one
    (drawn with a right click), False when it is part of a curve."""
    pts = [(w[0], w[1]) for w in waypoints]
    modes = [w[2] if len(w) > 2 else CURVE for w in waypoints]
    if len(pts) < 2:
        return [(x, y, True) for x, y in pts]
    if not smooth:
        modes = [STRAIGHT] * len(pts)
    out = [(pts[0][0], pts[0][1], True)]
    straight = [] if legs is None else legs
    i, n = 0, len(pts)
    while i < n - 1:
        if modes[i] == CURVE and modes[i + 1] == CURVE:
            j = i + 1                       # end of this run of curve legs
            while j < n - 1 and modes[j + 1] == CURVE:
                j += 1
            if j == i + 1:
                # a "curve" through just two points is a straight line: one
                # leg, not a line chopped into spacing-sized pieces
                out.append((pts[j][0], pts[j][1], True))
                straight.append(True)
                i = j
                continue
            curve = resample(catmull_rom(pts[i:j + 1]), spacing)
            for x, y in curve[1:-1]:
                out.append((x, y, False))
                straight.append(False)
            # the run's last point: a corner unless the route ends there
            out.append((pts[j][0], pts[j][1], True))
            straight.append(False)
            i = j
        else:
            out.append((pts[i + 1][0], pts[i + 1][1], True))
            straight.append(True)
            i += 1
    return out


def resample(poly, spacing):
    """Points every `spacing` inches along a polyline, last one kept."""
    if len(poly) < 2:
        return [tuple(p) for p in poly]
    spacing = max(1.0, spacing)
    out = [tuple(poly[0])]
    carry = 0.0
    for (x0, y0), (x1, y1) in zip(poly, poly[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg < 1e-9:
            continue
        d = spacing - carry
        while d <= seg:
            t = d / seg
            out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
            d += spacing
        carry = (carry + seg) % spacing
    if math.hypot(out[-1][0] - poly[-1][0], out[-1][1] - poly[-1][1]) > 0.25:
        out.append(tuple(poly[-1]))
    elif len(out) > 1:
        out[-1] = tuple(poly[-1])
    return out


PID_FIELDS = ("kP", "kI", "kD", "windup", "smallErr", "smallTime", "largeErr", "largeTime",
              "slew")


def config_lines():
    """The robot's lemlib setup, quoted from src/main.cpp -- the drivetrain
    and the two PID controllers the route was planned against, so a path
    read back later says what tuning it was made for. Falls back to
    RobotSpec's numbers if main.cpp isn't readable."""
    out = []
    path = os.path.join(HERE, "..", "src", "main.cpp")
    try:
        src = open(path, encoding="utf-8").read()
    except OSError:
        src = ""
    import re
    for pattern in (r"^\s*lemlib::Drivetrain\s+.*$", r"^\s*lemlib::OdomSensors\s+.*$",
                    r"^\s*lemlib::ControllerSettings\s+.*$", r"^\s*lemlib::Chassis\s+.*$"):
        out += [m.group(0).strip() for m in re.finditer(pattern, src, re.M)]
    if not out:      # no main.cpp -- write what the preview is actually using
        out = [f"lemlib::Drivetrain drivetrain(&left, &right, {SPEC.trackWidth:g}, "
               f"lemlib::Omniwheel::NEW_{str(SPEC.wheelDiameter).replace('.', '')}, "
               f"{SPEC.rpm:g}, 2);"]
        for name, gains in (("lateral_controller", SPEC.lateral),
                            ("angular_controller", SPEC.angular)):
            vals = ", ".join(f"{gains[k]:g}" for k in PID_FIELDS)
            out.append(f"lemlib::ControllerSettings {name}({vals});")
    return out


def pid_summary():
    """Both controllers' gains spelled out, so the numbers in the brackets
    above don't have to be counted off by hand."""
    out = []
    for label, gains in (("lateral (drive)", SPEC.lateral), ("angular (turn)", SPEC.angular)):
        out.append(f"{label:16} kP {gains['kP']:g}  kI {gains['kI']:g}  kD {gains['kD']:g}  "
                   f"windup {gains['windup']:g}")
        out.append(f"{'':16} exit: small {gains['smallErr']:g} for {gains['smallTime']:.0f} ms, "
                   f"large {gains['largeErr']:g} for {gains['largeTime']:.0f} ms, "
                   f"slew {gains['slew']:g}")
    return out


def export_code(blocks, start=None, calibrate=True):
    lines = ["// Generated by tools/path_planner.py -- paste into an autonomous routine.",
             "// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.",
             "//",
             "// Planned against this robot configuration (src/main.cpp):"]
    lines += [f"//   {line}" for line in config_lines()]
    lines.append("//")
    lines += [f"//   {line}" for line in pid_summary()]
    lines.append("")
    if calibrate:
        lines += [
            "// Calibrates the IMU and starts odometry. It blocks for ~3 s and the",
            "// robot must be still and untouched while it runs. initialize() already",
            "// calibrates on startup, so drop this line if the robot has been sitting",
            "// since then -- it re-zeroes the heading, hence the setPose below it.",
            "chassis.calibrate();",
        ]
    if start is not None:
        lines.append(f"chassis.setPose({start[0]:.2f}, {start[1]:.2f}, {start[2]:.2f});"
                     "  // start pose")
    if calibrate or start is not None:
        lines.append("")
    for i, b in enumerate(blocks):
        lines.append(f"{block_code(b)}  // {i + 1}: {block_summary(b)}")
    return "\n".join(lines) + "\n"


AUTONOMOUS_CPP = os.path.join(HERE, "..", "src", "autonomous.cpp")
AUTONOMOUS_HPP = os.path.join(HERE, "..", "include", "autonomous.hpp")


# Globals declared in motors.hpp: an auto function may not reuse these names.
RESERVED_NAMES = {"controller", "chassis", "lift", "claw", "claw2", "imu", "pinsensor", "liftlimitswitch", "liftbumper",
                  "left_motor_group", "right_motor_group", "verticalrotation", "horizontalrotation"}


def auto_function_name(stem):
    """A C++ function name from a plan's file name: letters, digits and
    underscores, never starting with a digit."""
    name = re.sub(r"\W+", "_", stem).strip("_").lower() or "planned_auto"
    if name in RESERVED_NAMES:      # would clash with a global of the same name (e.g. `controller`)
        name += "_auto"
    return "auto_" + name if name[0].isdigit() else name


SHOOT_MARK = "// planner-shoot "
SHOOT_END = "// planner-shoot-end"


def auto_block_lines(blocks, indent="    "):
    """The C++ lines of a plan's blocks. A Shoot at goal is written as the blocks it expands to,
    between a marker holding the original block and an end marker, so reading the function back
    (Edit auto) gives the one editable block again instead of the loose moves."""
    lines = []
    for i, b in enumerate(blocks):
        if "_shoot" in b:
            lines.append(f"{indent}{SHOOT_MARK}{b['_shoot']}")
        lines.append(f"{indent}{block_code(b)}  // {i + 1}: {block_summary(b)}")
        if b.get("_shootEnd"):
            lines.append(f"{indent}{SHOOT_END}")
    return lines


def write_text_atomic(path, text, newline=None):
    """Replace `path` with `text` in one step: it is written to a temporary file beside it first,
    so a crash or a full disk part way through leaves the old file as it was."""
    fd, tmp = tempfile.mkstemp(dir=os.path.dirname(os.path.abspath(path)), suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline=newline) as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        if os.path.exists(path):
            shutil.copymode(path, tmp)
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):         # only still there when something above failed
            os.remove(tmp)


def write_auto_function(name, blocks, start, cpp_path=AUTONOMOUS_CPP, hpp_path=AUTONOMOUS_HPP):
    """Write the plan into autonomous.cpp as `void name()` and declare it in
    autonomous.hpp. Saving the same plan again replaces its function -- it
    lives between BEGIN/END planner marker comments, so nothing else in the
    file is touched. A name already taken by hand-written code is never
    overwritten: the function gets a `_planned` suffix instead. It goes just
    above runAutonomous() (or at the end of the file). Returns the name
    actually used and whether an earlier version of it was replaced."""
    def read(path):
        with open(path, encoding="utf-8", newline="") as f:
            raw = f.read()
        crlf = "\r\n" in raw
        return raw.replace("\r\n", "\n"), crlf

    def write(path, text, crlf):
        write_text_atomic(path, text.replace("\n", "\r\n") if crlf else text, newline="")

    def block_re(n):
        return re.compile(rf"^// BEGIN planner: {re.escape(n)}\b.*?^// END planner: "
                          rf"{re.escape(n)}[^\n]*\n?", re.M | re.S)

    cpp, crlf = read(cpp_path)
    if any(b["kind"] in ("liftCombo", "liftToLevel", "shootToGoal", "autoGrabPin", "goToPin", "liftWait", "liftToAngle")
           or (b["kind"] == "homeLift" and b.get("waitLift") == "NO") for b in blocks) and \
            '#include "lift_tuning.hpp"' not in cpp:
        cpp = '#include "lift_tuning.hpp"\n' + cpp      # liftGoToLevel() lives there
    handwritten = re.compile(r"^[ \t]*(?:static\s+)?void\s+(\w+)\s*\(", re.M)
    others = block_re(name).sub("", cpp)          # the file without this plan's own copy
    taken = {m.group(1) for m in handwritten.finditer(others)}
    final = name
    while final in taken:
        final += "_planned"

    body = [f"// BEGIN planner: {final}  (tools/path_planner.py -- saving this plan again "
            "replaces everything up to END)",
            "// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.",
            f"void {final}() {{",
            f"    chassis.setPose({start[0]:.2f}, {start[1]:.2f}, {start[2]:.2f});  // start pose"]
    body += auto_block_lines(blocks)
    body += ["}", f"// END planner: {final}", ""]
    code = "\n".join(body)

    replaced = bool(block_re(final).search(cpp))
    if replaced:
        cpp = block_re(final).sub(lambda _m: code, cpp, count=1)
    else:
        lines = cpp.split("\n")
        at = next((i for i, ln in enumerate(lines) if re.match(r"\s*void\s+runAutonomous\s*\(", ln)),
                  None)
        if at is None:
            cpp = cpp.rstrip("\n") + "\n\n" + code
        else:
            while at > 0 and lines[at - 1].lstrip().startswith("//"):   # keep its comment with it
                at -= 1
            lines[at:at] = code.split("\n")      # code ends in "\n": one blank line after it
            cpp = "\n".join(lines)
    write(cpp_path, cpp, crlf)

    try:
        hpp, hcrlf = read(hpp_path)
    except OSError:
        return final, replaced
    if not re.search(rf"\bvoid\s+{re.escape(final)}\s*\(\s*\)\s*;", hpp):
        decl = f"void {final}();"
        lines = hpp.split("\n")
        at = next((i for i, ln in enumerate(lines)
                   if re.match(r"\s*void\s+runAutonomous\s*\(", ln)), None)
        if at is None:
            hpp = hpp.rstrip("\n") + "\n" + decl + "\n"
        else:
            lines.insert(at, decl)
            hpp = "\n".join(lines)
        write(hpp_path, hpp, hcrlf)
    return final, replaced


def list_planner_functions(cpp_path=AUTONOMOUS_CPP):
    """Names of the functions the planner wrote into autonomous.cpp (the ones
    between BEGIN/END planner markers), in file order."""
    try:
        with open(cpp_path, encoding="utf-8") as f:
            text = f.read()
    except OSError:
        return []
    return re.findall(r"^// BEGIN planner: (\w+)", text, re.M)


AUTON_SELECT_CPP = os.path.join(HERE, "..", "src", "auton_select.cpp")
SRC_DIRS = [os.path.join(HERE, "..", "src"), os.path.join(HERE, "..", "include")]


def _read_keep_eol(path):
    with open(path, encoding="utf-8", newline="") as f:
        raw = f.read()
    return raw.replace("\r\n", "\n"), "\r\n" in raw


def _write_keep_eol(path, text, crlf):
    write_text_atomic(path, text.replace("\n", "\r\n") if crlf else text, newline="")


def _planner_block_re(name):
    return re.compile(rf"^// BEGIN planner: {re.escape(name)}\b.*?^// END planner: "
                      rf"{re.escape(name)}[^\n]*\n?", re.M | re.S)


def _decl_re(name):
    return re.compile(rf"^[ \t]*void\s+{re.escape(name)}\s*\(\s*\)\s*;[ \t]*\n?", re.M)


def _routine_re(name):
    """A line of the AUTONS list in auton_select.cpp: {"key", "LABEL", "note", function},"""
    return re.compile(rf'^([ \t]*\{{\s*"){re.escape(name)}("\s*,\s*")([^"]*)("\s*,\s*"[^"]*"\s*,\s*)'
                      rf'{re.escape(name)}(\s*\}}\s*,?[^\n]*)\n?', re.M)


def routine_label(name):
    """The brain-screen label the AUTONS list would show for a routine called `name`."""
    return name.upper().replace("_", " ")


def plan_files_for(name, plans_dir=None):
    """The tools/plans/*.json files that save into `void name()`."""
    plans_dir = plans_dir or PLANS_DIR
    try:
        names = sorted(os.listdir(plans_dir))
    except OSError:
        return []
    return [os.path.join(plans_dir, fn) for fn in names
            if fn.endswith(".json") and auto_function_name(os.path.splitext(fn)[0]) == name]


def auto_references(name, cpp_path=AUTONOMOUS_CPP, hpp_path=AUTONOMOUS_HPP,
                    select_path=AUTON_SELECT_CPP, src_dirs=None):
    """Places in the robot code that use `name` other than the ones delete / rename look after
    (its planner function, its declaration, its line in the AUTONS list): ["file:line", ...]."""
    def key(p):
        return os.path.normcase(os.path.abspath(p))

    # what is blanked out of each file before searching it (kept as blank lines, so numbers hold)
    owned = {key(cpp_path): _planner_block_re(name), key(hpp_path): _decl_re(name),
             key(select_path): _routine_re(name)}
    paths = {key(p): p for p in (cpp_path, hpp_path, select_path)}
    for d in src_dirs if src_dirs is not None else SRC_DIRS:
        for root, _dirs, fns in os.walk(d):
            for fn in fns:
                if os.path.splitext(fn)[1] in (".c", ".cpp", ".h", ".hpp"):
                    paths.setdefault(key(os.path.join(root, fn)), os.path.join(root, fn))
    word = re.compile(rf"\b{re.escape(name)}\b")
    found = []
    for k, path in sorted(paths.items()):
        try:
            text, _ = _read_keep_eol(path)
        except OSError:
            continue
        if k in owned:
            text = owned[k].sub(lambda m: "\n" * m.group(0).count("\n"), text)
        for i, line in enumerate(text.split("\n")):
            code = re.sub(r'"(?:[^"\\]|\\.)*"', '""', line).split("//", 1)[0]  # not in text or comments
            if word.search(code):
                try:
                    shown = os.path.relpath(path, os.path.join(HERE, ".."))
                except ValueError:          # another drive
                    shown = path
                found.append(f"{shown}:{i + 1}")
    return found


def _auton_routine_count(select_text):
    m = re.search(r"kRoutines\[\]\s*=\s*\{(.*?)^\};", select_text, re.M | re.S)
    if not m:
        return None
    return len(re.findall(r'^[ \t]*\{\s*"', m.group(1), re.M))


def delete_auto_function(name, cpp_path=AUTONOMOUS_CPP, hpp_path=AUTONOMOUS_HPP,
                         select_path=AUTON_SELECT_CPP, plans_dir=None, src_dirs=None):
    """Remove a planner-written route: its function in autonomous.cpp, its declaration in
    autonomous.hpp, its line in the AUTONS list (auton_select.cpp) and its tools/plans file(s).
    Raises ValueError, changing nothing, when it is not a planner route, when other code still
    calls it, or when it is the only routine left in the AUTONS list. Returns what was removed."""
    cpp, crlf = _read_keep_eol(cpp_path)
    if not _planner_block_re(name).search(cpp):
        raise ValueError(f"{name}() is not a planner route in autonomous.cpp.")
    refs = auto_references(name, cpp_path, hpp_path, select_path, src_dirs)
    if refs:
        raise ValueError(f"{name}() is still used here:\n  " + "\n  ".join(refs[:10])
                         + "\nRemove those calls first.")
    try:
        sel, scrlf = _read_keep_eol(select_path)
    except OSError:
        sel = None
    in_list = sel is not None and bool(_routine_re(name).search(sel))
    if in_list and _auton_routine_count(sel) == 1:
        raise ValueError(f"{name} is the only routine on the AUTONS list (auton_select.cpp). "
                         "Add another one there first.")
    removed = [f"void {name}() in src/autonomous.cpp"]
    _write_keep_eol(cpp_path, _planner_block_re(name).sub("", cpp, count=1), crlf)
    try:
        hpp, hcrlf = _read_keep_eol(hpp_path)
        if _decl_re(name).search(hpp):
            _write_keep_eol(hpp_path, _decl_re(name).sub("", hpp, count=1), hcrlf)
            removed.append("its declaration in include/autonomous.hpp")
    except OSError:
        pass
    if in_list:
        _write_keep_eol(select_path, _routine_re(name).sub("", sel, count=1), scrlf)
        removed.append("its entry on the AUTONS list (src/auton_select.cpp)")
    for path in plan_files_for(name, plans_dir):
        os.remove(path)
        removed.append(f"tools/plans/{os.path.basename(path)}")
    return removed


def rename_auto_function(old, new_text, cpp_path=AUTONOMOUS_CPP, hpp_path=AUTONOMOUS_HPP,
                         select_path=AUTON_SELECT_CPP, plans_dir=None, src_dirs=None):
    """Rename a planner-written route everywhere the planner keeps it: the function (and its
    BEGIN/END markers) in autonomous.cpp, its declaration, its AUTONS list entry (key, function
    and -- when it was the one made from the name -- its label) and its tools/plans file.
    Raises ValueError, changing nothing, when the new name is taken or other code calls the old
    one. Returns the new name (made a valid C++ name, as for a new route)."""
    plans_dir = plans_dir or PLANS_DIR
    new = auto_function_name(new_text.strip()) if new_text and new_text.strip() else ""
    if not new:
        raise ValueError("Give the route a name.")
    if new == old:
        raise ValueError(f"It is already called {old}.")
    cpp, crlf = _read_keep_eol(cpp_path)
    m = _planner_block_re(old).search(cpp)
    if not m:
        raise ValueError(f"{old}() is not a planner route in autonomous.cpp.")
    try:
        hpp, hcrlf = _read_keep_eol(hpp_path)
    except OSError:
        hpp = None
    try:
        sel, scrlf = _read_keep_eol(select_path)
    except OSError:
        sel = None
    # anywhere in the robot code (a function, a variable, another route) or as a plan file
    if new in list_planner_functions(cpp_path) or auto_references(new, cpp_path, hpp_path, select_path, src_dirs) \
            or (sel is not None and f'"{new}"' in sel) \
            or os.path.exists(os.path.join(plans_dir, new + ".json")) \
            or plan_files_for(new, plans_dir):
        raise ValueError(f"The name {new} is already used. Pick another one.")
    refs = auto_references(old, cpp_path, hpp_path, select_path, src_dirs)
    if refs:
        raise ValueError(f"{old}() is still used here:\n  " + "\n  ".join(refs[:10])
                         + "\nChange those calls by hand, or remove them first.")

    block = m.group(0)
    block = re.sub(rf"^(// (?:BEGIN|END) planner: ){re.escape(old)}\b", rf"\g<1>{new}", block,
                   flags=re.M)
    block = re.sub(rf"^(\s*void\s+){re.escape(old)}(\s*\()", rf"\g<1>{new}\g<2>", block,
                   count=1, flags=re.M)
    _write_keep_eol(cpp_path, cpp[:m.start()] + block + cpp[m.end():], crlf)
    if hpp is not None and _decl_re(old).search(hpp):
        hpp = re.sub(rf"^([ \t]*void\s+){re.escape(old)}(\s*\(\s*\)\s*;)", rf"\g<1>{new}\g<2>",
                     hpp, count=1, flags=re.M)
        _write_keep_eol(hpp_path, hpp, hcrlf)
    if sel is not None and _routine_re(old).search(sel):
        def entry(mm):
            label = routine_label(new) if mm.group(3) == routine_label(old) else mm.group(3)
            return (f"{mm.group(1)}{new}{mm.group(2)}{label}{mm.group(4)}{new}{mm.group(5)}"
                    + ("\n" if mm.group(0).endswith("\n") else ""))
        _write_keep_eol(select_path, _routine_re(old).sub(entry, sel, count=1), scrlf)
    files = plan_files_for(old, plans_dir)
    if files:
        os.replace(files[0], os.path.join(plans_dir, new + ".json"))
    return new


_DIR_FROM_ENUM = {v: k for k, v in DIR_ENUM.items()}
# positional (non-option) arguments of each call, in order
_CALL_ARGS = {
    "turnToHeading": ["theta", "timeout"],
    "turnToPoint": ["x", "y", "timeout"],
    "swingToHeading": ["theta", "side", "timeout"],
    "swingToPoint": ["x", "y", "side", "timeout"],
    "moveToPoint": ["x", "y", "timeout"],
    "moveToPointDecel": ["x", "y", "timeout", "decelRange", "decelSpeed"],
    "moveToPointSmooth": ["x", "y", "timeout", "decelRange", "decelSpeed", "_async", "decelSteps"],
    "moveToPointStrict": ["x", "y", "timeout", "contactIn"],
    "moveToPose": ["x", "y", "theta", "timeout"],
}


def _typed(name, text):
    """A call argument as the value type the block parameter wants."""
    text = text.strip()
    if name == "side":
        return text.split("::")[-1]
    return int(float(text)) if PARAM_SPEC[name][1] == "int" else float(text)


def parse_auto_line(line):
    """Turn one generated line of C++ back into a block (inverse of block_code).
    Returns the block, or None if the line isn't one the planner writes."""
    code, _, comment = line.partition("//")
    code = code.strip()
    if not code:
        return None
    m = re.fullmatch(r"clawsClose\((?:(true|false)(?:,\s*(true|false))?)?\);", code)
    if m:   # (older plans may pass which claws -- there is only one now)
        return new_block("claw", clawWhich="CLAW", clawState="ON")
    if re.fullmatch(r"(claw2?\.(extend|retract)\(\);\s*)+", code):
        calls = re.findall(r"(claw2?)\.(extend|retract)\(\)", code)
        return new_block("claw", clawWhich="CLAW",
                         clawState="ON" if calls[0][1] == "extend" else "OFF")
    if re.fullmatch(r"while\s*\(\s*chassis\.isInMotion\(\)\s*\)\s*pros::delay\(10\);", code):
        return new_block("waitUntilDone")
    m = re.fullmatch(r"if \(!pinPickup\((true|false), (\d+), (true|false), (true|false)"
                     r"(?:, (true|false))?\)\) return;", code)
    if m:
        return new_block("pinPickup", getPinFromIntake=m.group(1) == "true", ms=int(m.group(2)),
                         useSensor=m.group(3) == "true", stopIfNoPin=m.group(4) == "true",
                         waitRaise=m.group(5) != "false")
    m = re.fullmatch(r"(?:if \(!)?liftWaitDone\((\d+)\)(?:\) return)?;", code)
    if m:
        return new_block("liftWait", timeout=int(m.group(1)))
    m = re.fullmatch(r"(?:chassis\.|pros::)?(\w+)\((.*)\);", code)
    if not m:
        return None
    fn, args = m.group(1), m.group(2)
    if fn == "setClawPiston":
        return new_block("claw", clawState="ON" if args.strip() == "true" else "OFF")
    if fn == "homeLiftArm":
        return new_block("homeClawArm")
    if fn == "homeLift":
        return new_block("homeLift")
    if fn == "liftHomeAsync":
        return new_block("homeLift", waitLift="NO")
    if fn == "waitUntilDone":
        return new_block("waitUntilDone")
    if fn == "delay":
        return new_block("wait", ms=int(float(args)))
    opts = re.search(r"\{(.*)\}", args)
    pos = [a.strip() for a in (args[:opts.start()] + args[opts.end():] if opts else args).split(",")
           if a.strip()]
    if fn == "setPose":
        x, y, th = (float(a) for a in pos)
        return new_block("setPose", x=x, y=y, theta=th)
    if fn == "driveUntilStall":     # driveUntilStall(x, y, theta[, forwards, maxSpeed, timeout, minSpeed,
        #                                  stallMs, stallRpm])
        vals = dict(x=float(pos[0]), y=float(pos[1]), theta=float(pos[2]))
        if len(pos) > 3:
            vals["forwards"] = pos[3] == "true"
        if len(pos) > 4:
            vals["maxSpeed"] = float(pos[4])
        if len(pos) > 5:
            vals["timeout"] = int(float(pos[5]))
        if len(pos) > 6:
            vals["minSpeed"] = float(pos[6])
        if len(pos) > 7:
            vals["stallMs"] = int(float(pos[7]))
        if len(pos) > 8:
            vals["stallRpm"] = float(pos[8])
        return new_block("stallReset", **vals)
    if fn == "driveStraight":       # driveStraight(inches[, timeout, maxSpeed])
        inches = float(pos[0])
        vals = dict(distance=abs(inches), forwards=inches >= 0)
        if len(pos) > 1:
            vals["timeout"] = int(float(pos[1]))
        if len(pos) > 2:
            vals["maxSpeed"] = float(pos[2])
        return new_block("driveStraight", **vals)
    if fn == "liftRunCombo":
        return new_block("liftCombo", combo=LIFT_COMBOS[int(pos[0])],
                         waitLift="NO" if pos[1] == "true" else "YES")
    if fn == "liftRunLevel":
        return new_block("liftToLevel", level=LIFT_LEVELS[int(pos[0])],
                         position="DROP" if pos[1] == "true" else "LIFT",
                         waitLift="NO" if pos[2] == "true" else "YES", timeout=int(pos[3]))
    if fn in ("liftGoToLevel", "liftDropAtLevel"):
        level = LIFT_LEVELS[min(int(pos[0]), len(LIFT_LEVELS) - 1)]
        if fn == "liftDropAtLevel":
            return new_block("liftToLevel", level=level, position="DROP", timeout=int(pos[1]))
        return new_block("liftToLevel", level=level, position="LIFT",
                         waitLift="YES" if pos[1] == "true" else "NO", timeout=int(pos[2]))
    if fn == "turnHold":            # turnHold(theta, timeout[, maxSpeed, hold])
        vals = dict(theta=float(pos[0]), timeout=int(float(pos[1])))
        if len(pos) > 2:
            vals["maxSpeed"] = float(pos[2])
        if len(pos) > 3:
            vals["holdPosition"] = "YES" if pos[3] == "true" else "NO"
        return new_block("holdTurn", **vals)
    if fn == "holdPosition":        # holdPosition(timeout[, maxSpeed])
        vals = dict(timeout=int(float(pos[0])))
        if len(pos) > 1:
            vals["maxSpeed"] = float(pos[1])
        return new_block("holdPose", **vals)
    if fn == "liftRunAngle":
        return new_block("liftToAngle", angle=float(pos[0]),
                         waitLift="NO" if pos[1] == "true" else "YES", timeout=int(pos[2]))
    if fn == "clawArmRunAngle":
        return new_block("clawArmToAngle", armAngle=float(pos[0]),
                         waitLift="NO" if pos[1] == "true" else "YES", timeout=int(pos[2]))
    if fn == "shootToGoal":
        return new_block("shootToGoal", timeout=int(float(pos[0])) if pos else 2000)
    if fn == "pinAutoGrabEnable":
        return new_block("autoGrabPin", grab="ON" if args.strip() == "true" else "OFF")
    if fn == "odomReset":
        yn = lambda s: "YES" if s == "true" else "NO"
        if len(pos) >= 4:   # the old odomReset(back, left, right, max[, heading]): right and heading are gone
            return new_block("odomReset", odomBack=yn(pos[0]), odomLeft=yn(pos[1]), maxCorrection=float(pos[3]))
        return new_block("odomReset", odomBack=yn(pos[0]), odomLeft=yn(pos[1]),
                         maxCorrection=float(pos[2]) if len(pos) > 2 else 4.0)
    if fn == "goToPin":     # goToPin(x, y, level, timeout, maxSpeed, forwards[, reach, decelRange, decelSpeed])
        vals = dict(x=float(pos[0]), y=float(pos[1]),
                    level=LIFT_LEVELS[min(int(pos[2]), len(LIFT_LEVELS) - 1)],
                    timeout=int(pos[3]), maxSpeed=float(pos[4]), forwards=pos[5] == "true")
        if len(pos) >= 9:   # older exports stop at forwards: reach 0, no slow-down
            vals.update(reach=float(pos[6]), decelRange=float(pos[7]), decelSpeed=float(pos[8]))
            vals["wallPin"] = len(pos) >= 10 and pos[9] == "true"
            vals["useVision"] = len(pos) < 11 or pos[10] == "true"     # not written = the default (on)
            vals["useIR"] = len(pos) < 12 or pos[11] == "true"
            vals["usePose"] = len(pos) >= 13 and pos[12] == "true"
            vals["earlyExitRange"] = float(pos[13]) if len(pos) >= 14 else GO_TO_PIN_EXIT
        else:
            vals.update(reach=0.0, decelRange=0.0)
        return new_block("goToPin", **vals)
    if fn not in _CALL_ARGS:
        return None
    kind = "moveToPoint" if fn in ("moveToPointDecel", "moveToPointSmooth", "moveToPointStrict") else fn
    vals = {}
    for name, text in zip(_CALL_ARGS[fn], pos):
        if not name.startswith("_"):
            vals[name] = _typed(name, text)
    if opts:
        for key, text in re.findall(r"\.(\w+)\s*=\s*([^,]+)", opts.group(1)):
            if key == "forwards":
                vals[key] = text.strip() == "true"
            elif key == "direction":
                vals[key] = _DIR_FROM_ENUM.get(text.strip().split("::")[-1], "AUTO")
            elif key in PARAM_SPEC:
                vals[key] = _typed(key, text)
    # a swing's backwards flag isn't exported to C++; the trailing comment keeps it
    if kind.startswith("swing") and re.search(r"\bBWD\b", comment):
        vals["forwards"] = False
    block = new_block(kind, **{k: v for k, v in vals.items() if k in KIND_PARAMS[kind]})
    if fn == "moveToPointStrict":
        block.update(strict=True, contactIn=float(vals.get("contactIn", 0.0)))
    return block


def read_auto_function(name, cpp_path=AUTONOMOUS_CPP):
    """Read a planner-written function back out of autonomous.cpp.
    Returns (start, blocks, skipped): the start pose, the blocks, and the lines
    that couldn't be understood (e.g. hand-edited ones) and were left out."""
    with open(cpp_path, encoding="utf-8") as f:
        text = f.read().replace("\r\n", "\n")
    m = re.search(rf"^// BEGIN planner: {re.escape(name)}\b.*?^// END planner: "
                  rf"{re.escape(name)}", text, re.M | re.S)
    if not m:
        raise KeyError(name)
    start, blocks, skipped = [0.0, 0.0, 0.0], [], []
    in_shoot = False        # between a Shoot at goal marker and its end: the expanded blocks
    for line in m.group(0).split("\n"):
        s = line.strip()
        if s.startswith(SHOOT_END):
            in_shoot = False
            continue
        if s.startswith(SHOOT_MARK):
            try:
                src = json.loads(s[len(SHOOT_MARK):])
                kind = src.get("kind", "shootAtGoal")
                if kind not in EXPANDED:
                    raise ValueError(kind)
                blocks.append(new_block(kind, **{k: v for k, v in src.items() if k != "kind"}))
                in_shoot = True
            except (ValueError, AttributeError):
                pass        # unreadable marker: fall back to the loose blocks below it
            continue
        if in_shoot:
            continue
        if not s or s.startswith("//") or re.match(r"void\s+\w+\s*\(\s*\)\s*\{", s) or s == "}":
            continue
        if "// start pose" in s:
            nums = re.search(r"setPose\(([^)]*)\)", s)
            if nums:
                start = [float(v) for v in nums.group(1).split(",")]
            continue
        try:
            b = parse_auto_line(s)
        except (ValueError, IndexError):
            b = None
        if b is None:
            skipped.append(s)
        else:
            blocks.append(b)
    return start, blocks, skipped


# ─── Simulated route (for drawing the plan) ────────────────────────────────
# A small kinematic simulation of what lemlib 0.5 actually does with each
# block, on a differential-drive model of this robot, so the preview
# shows the curve a moveToPoint really takes (the robot turns *while*
# driving), the boomerang path of moveToPose, that a swing turn moves the
# robot (it pivots around the locked side), how backwards moves approach,
# and where min/max speed and early-exit cut things short.
#
# Control laws are transcribed from lemlib's motions (moveToPoint.cpp,
# moveToPose.cpp, turnTo.cpp, swingTo.cpp): same error terms, same PID
# form (per-loop derivative, 10 ms loop), same clamps. What it can't know
# is friction, wheel slip and motor lag, so treat it as "the shape and
# roughly where it ends", not a guarantee to the inch.

LOOP_S = 0.010   # lemlib motion loop period


class RobotSpec:
    """Robot dimensions, drivetrain and PID settings from src/main.cpp."""
    length = DEFAULT_ROBOT_IN
    width = DEFAULT_ROBOT_IN
    trackWidth = 15.0        # in
    wheelDiameter = 3.25     # in
    rpm = 458.0
    horizontalDrift = 2.0    # the drivetrain's; a moveToPose with horizontalDrift 0 uses it
    lateral = dict(kP=10, kI=0, kD=28, windup=3, smallErr=1, smallTime=100, largeErr=3,
                   largeTime=500, slew=20)
    angular = dict(kP=5.6, kI=0.001, kD=28.59, windup=0, smallErr=0, smallTime=0, largeErr=0,
                   largeTime=0, slew=0)

    @property
    def size(self):
        return self.length, self.width

    @property
    def maxVel(self):   # in/s at full power
        return self.rpm * math.pi * self.wheelDiameter / 60.0

    @classmethod
    def fromMainCpp(cls):
        spec = cls()
        path = os.path.join(HERE, "..", "src", "main.cpp")
        try:
            with open(path, encoding="utf-8") as file:
                src = file.read()
        except OSError:
            return spec
        number = r"([+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)[fFlL]?"
        constants = dict(re.findall(rf"(?m)^\s*constexpr\s+(?:double|float|int)\s+(\w+)\s*=\s*{number}\s*;", src))

        def positive_value(argument, fallback):
            argument = argument.strip()
            match = re.fullmatch(number, constants.get(argument, argument))
            if match:
                value = float(match.group(1))
                if math.isfinite(value) and value > 0:
                    return value
            return fallback

        spec.length = positive_value("ROBOT_LENGTH", spec.length)
        spec.width = positive_value("ROBOT_WIDTH", spec.width)
        # The numbers may be written out or be constexpr names (TRACK_WIDTH, DRIVE_RPM): main.cpp
        # uses names, which this used to miss, leaving the simulation on a 15 in track.
        m = re.search(r"lemlib::Drivetrain\s+\w+\s*\([^,]+,[^,]+,\s*([\w.]+)\s*,\s*"
                      r"lemlib::Omniwheel::(\w+)\s*,\s*([\w.]+)\s*(?:,\s*([\w.]+))?", src)
        if m:
            spec.trackWidth = positive_value(m.group(1), spec.trackWidth)
            spec.wheelDiameter = {"NEW_2": 2.0, "NEW_275": 2.75, "OLD_275": 2.75, "NEW_325": 3.25,
                                  "OLD_325": 3.25, "NEW_4": 4.0, "OLD_4": 4.0}.get(m.group(2), 3.25)
            spec.rpm = positive_value(m.group(3), spec.rpm)
            if m.group(4):
                spec.horizontalDrift = positive_value(m.group(4), spec.horizontalDrift)
        keys = ("kP", "kI", "kD", "windup", "smallErr", "smallTime", "largeErr", "largeTime", "slew")
        for name, attr in (("lateral_controller", "lateral"), ("angular_controller", "angular")):
            m = re.search(r"lemlib::ControllerSettings\s+" + name + r"\s*\(([^)]*)\)", src)
            if m:
                vals = [float(v) for v in m.group(1).split(",")]
                if len(vals) == 9:
                    setattr(spec, attr, dict(zip(keys, vals)))
        return spec


SPEC = RobotSpec.fromMainCpp()


class PID:
    """lemlib::PID -- derivative is per loop, not per second."""
    def __init__(self, c):
        self.kP, self.kI, self.kD, self.windup = c["kP"], c["kI"], c["kD"], c["windup"]
        self.integral = 0.0
        self.prev = 0.0

    def update(self, err):
        self.integral += err
        if (err > 0) != (self.prev > 0) or (self.windup and abs(err) > self.windup):
            self.integral = 0.0
        d = err - self.prev
        self.prev = err
        return err * self.kP + self.integral * self.kI + d * self.kD


class ExitCondition:
    """lemlib::ExitCondition -- true once |err| has stayed inside `range`
    for `time` ms. range 0 (as in this robot's angular settings) never
    exits, exactly like the real thing: those motions run to timeout."""
    def __init__(self, rng, ms):
        self.rng, self.ms = rng, ms
        self.since = None

    def update(self, err, now):
        if self.rng <= 0 or abs(err) > self.rng:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= self.ms


def angle_err(target, current, direction="AUTO"):
    """Signed degrees to get from `current` to `target` heading: shortest
    way for AUTO, always clockwise (positive) for CW, counter (negative)
    for CCW -- lemlib::angleError."""
    e = (target - current) % 360
    if direction == "CW":
        return e
    if direction == "CCW":
        return e - 360
    return e - 360 if e > 180 else e


def swing_side(err, forwards=True):
    """Which side a swing locks for a turn of `err` degrees (positive =
    clockwise). Clockwise with the right side locked drives the left side
    forwards, so the robot swings forwards; locking the left instead drives
    the right side backwards -- a backward swing."""
    right = err > 0
    return "RIGHT" if right == bool(forwards) else "LEFT"


def heading_to(x0, y0, x1, y1, forwards=True):
    """Compass heading (deg, 0 = +y, clockwise) from (x0,y0) to (x1,y1)."""
    th = math.degrees(math.atan2(x1 - x0, y1 - y0))
    return (th + (0 if forwards else 180)) % 360


def slew(target, current, step):
    if step <= 0:
        return target
    return max(current - step, min(current + step, target))


class Robot:
    """Differential-drive integration. Powers are -127..127 per side;
    heading is compass degrees (clockwise positive), lemlib's convention:
    left = lateral + angular, so positive angular turns clockwise."""
    # Motors and the robot's inertia can't change wheel speed instantly;
    # the sides follow their commanded speed with roughly this time
    # constant. Without it the model would flip full-forward/full-reverse
    # every loop and the D terms would turn that into a vibration that
    # never happens on a real drivetrain.
    TAU_S = 0.12

    recorder = None     # timeline() collects the pose after every loop here

    def __init__(self, x, y, th):
        self.x, self.y, self.th = x, y, th
        self.vl = self.vr = 0.0

    def step(self, left, right):
        k = SPEC.maxVel / 127.0
        a = LOOP_S / self.TAU_S
        self.vl += (max(-127, min(127, left)) * k - self.vl) * a
        self.vr += (max(-127, min(127, right)) * k - self.vr) * a
        vl, vr = self.vl, self.vr
        v = (vl + vr) / 2
        w = (vl - vr) / SPEC.trackWidth          # rad/s, clockwise positive
        self.th = (self.th + math.degrees(w * LOOP_S)) % 360
        r = math.radians(self.th)
        self.x += v * math.sin(r) * LOOP_S
        self.y += v * math.cos(r) * LOOP_S
        if Robot.recorder is not None:
            Robot.recorder.append((self.x, self.y, self.th))

    def pose(self):
        return (self.x, self.y, self.th)


def _apply_speed_limits(lateralOut, angularOut, maxSpeed, minSpeed, forwards, close):
    lateralOut = max(-maxSpeed, min(maxSpeed, lateralOut))
    angularOut = max(-maxSpeed, min(maxSpeed, angularOut))
    if not close:
        # never drive the wrong way while still far from the target
        lateralOut = max(lateralOut, 0) if forwards else min(lateralOut, 0)
        # keep at least minSpeed so chained motions don't stall
        if forwards and lateralOut < abs(minSpeed):
            lateralOut = abs(minSpeed)
        elif not forwards and lateralOut > -abs(minSpeed):
            lateralOut = -abs(minSpeed)
    # prevent motor saturation from eating the turn
    overturn = abs(angularOut) + abs(lateralOut) - maxSpeed
    if overturn > 0:
        lateralOut -= math.copysign(overturn, lateralOut)
    return lateralOut, angularOut


def sim_move_to_point(robot, b, trace, log=None):
    """lemlib moveToPoint: chase the point, turning while driving; once
    within 7.5 in it stops steering and just closes the distance."""
    fwd = b.get("forwards", True)
    tx, ty = b["x"], b["y"]
    lat, ang = PID(SPEC.lateral), PID(SPEC.angular)
    small = ExitCondition(SPEC.lateral["smallErr"], SPEC.lateral["smallTime"])
    large = ExitCondition(SPEC.lateral["largeErr"], SPEC.lateral["largeTime"])
    close = False
    prevLat = 0.0
    t = 0
    while t < b["timeout"]:
        x, y, th = robot.pose()
        eff = th if fwd else (th + 180) % 360
        d = math.hypot(tx - x, ty - y)
        if d < 7.5:
            if not close:
                # lemlib 0.5.x: once within 7.5 in the speed limit is REPLACED by
                # max(|last forward power|, 60) -- so a decelSpeed below 60 stops holding there
                closeCap = max(abs(prevLat), 60)
            close = True
        if b["minSpeed"] != 0 and d < b.get("earlyExitRange", 0):
            break       # lemlib: earlyExitRange only counts while minSpeed != 0
        angErr = angle_err(heading_to(x, y, tx, ty), eff)
        latErr = d * math.cos(math.radians(angErr))
        if not fwd:
            latErr = -latErr
        angOut = 0.0 if close else ang.update(angErr)
        latOut = slew(lat.update(latErr), prevLat, SPEC.lateral["slew"])
        top = b["maxSpeed"]
        if close and not b.get("decelRange", 0) > 0:
            top = closeCap      # (a decel move's last stretch is the brain's own approach: it holds)
        elif b.get("decelRange", 0) > 0 and d < b["decelRange"]:
            slow, steps = b.get("decelSpeed", 40), int(b.get("decelSteps", 1))
            if steps >= 2:      # ramp: the cap falls stage by stage (moveToPointSmooth)
                steps = min(8, steps)
                i = min(steps, int((b["decelRange"] - d) / b["decelRange"] * steps) + 1)
                top = min(top, slow + (b["maxSpeed"] - slow) * (steps - i) / steps)
            else:
                top = min(top, slow)                    # slowing down near the target
        latOut, angOut = _apply_speed_limits(latOut, angOut, top, b["minSpeed"], fwd, close)
        prevLat = latOut
        if small.update(latErr, t) or large.update(latErr, t):
            break
        robot.step(latOut + angOut, latOut - angOut)
        if log is not None:     # (ms, forward power, turn power, speed in/s, error)
            log.append((t, latOut, angOut, (robot.vl + robot.vr) / 2, latErr))
        t += LOOP_S * 1000
        trace.append((robot.x, robot.y))
    return t


def sim_move_to_pose(robot, b, trace, log=None):
    """lemlib moveToPose (boomerang): chase a carrot point pulled back from
    the target along the target heading by lead * distance, so the robot
    arrives facing the right way; horizontalDrift caps speed in tight
    curves; when close, the carrot becomes the target itself."""
    fwd = b.get("forwards", True)
    tx, ty = b["x"], b["y"]
    tth = b["theta"] if fwd else (b["theta"] + 180) % 360
    lead, drift = b.get("lead", 0.6), b.get("horizontalDrift", 0.0)
    if drift <= 0:      # lemlib: 0 means the drivetrain's horizontalDrift (2 here), not "no limit"
        drift = SPEC.horizontalDrift
    lat, ang = PID(SPEC.lateral), PID(SPEC.angular)
    small = ExitCondition(SPEC.lateral["smallErr"], SPEC.lateral["smallTime"])
    large = ExitCondition(SPEC.lateral["largeErr"], SPEC.lateral["largeTime"])
    close = False
    prevLat = 0.0
    t = 0
    while t < b["timeout"]:
        x, y, th = robot.pose()
        eff = th if fwd else (th + 180) % 360
        d = math.hypot(tx - x, ty - y)
        if d < 7.5:
            close = True
        if b["minSpeed"] != 0 and d < b.get("earlyExitRange", 0):
            break       # lemlib: earlyExitRange only counts while minSpeed != 0
        if close:
            cx, cy = tx, ty
        else:
            r = math.radians(tth)
            cx, cy = tx - d * lead * math.sin(r), ty - d * lead * math.cos(r)
        toCarrot = angle_err(heading_to(x, y, cx, cy), eff) if (cx, cy) != (x, y) else 0.0
        angErr = angle_err(tth, eff) if close else toCarrot
        dc = math.hypot(cx - x, cy - y)
        latErr = dc * math.cos(math.radians(toCarrot))
        if not fwd:
            latErr = -latErr
        angOut = ang.update(angErr)
        latOut = slew(lat.update(latErr), prevLat, SPEC.lateral["slew"])
        if drift > 0 and dc > 0.1:
            # curvature to the carrot -> max speed before the wheels slip (lemlib::getCurvature:
            # 2 * the carrot's distance off the heading line / distance^2). Worked out from the
            # compass heading's unit vector; lemlib's tan() form wants a math-convention angle.
            hr = math.radians(eff)
            xp = abs(math.sin(hr) * (cy - y) - math.cos(hr) * (cx - x))   # carrot off the heading line
            curv = (2 * xp) / (dc * dc)
            if abs(curv) > 1e-6:
                maxSlip = math.sqrt(drift * (1 / abs(curv)) * 9.8)
                latOut = max(-maxSlip, min(maxSlip, latOut))
        latOut, angOut = _apply_speed_limits(latOut, angOut, b["maxSpeed"], b["minSpeed"], fwd, close)
        prevLat = latOut
        if small.update(latErr, t) or large.update(latErr, t):
            break
        robot.step(latOut + angOut, latOut - angOut)
        if log is not None:     # (ms, forward power, turn power, speed in/s, error)
            log.append((t, latOut, angOut, (robot.vl + robot.vr) / 2, latErr))
        t += LOOP_S * 1000
        trace.append((robot.x, robot.y))
    return t


# Planning a shot tries many ways in, and they begin the same: most movements it simulates have
# been simulated before from exactly the same state. Those are looked up instead of run again.
MOTION_CACHE_MAX = 3000
_motion_cache = {}


def _cached_motion(run, robot, b, trace, *extra):
    """run(robot, b, trace, *extra), a movement's simulation, remembered. The result is the same
    to the last bit: the key is everything the simulation reads. A run that ended by itself
    holds for any timeout longer than it took; one cut short only for that same timeout."""
    timeout = b["timeout"]
    key = (run.__name__, robot.x, robot.y, robot.th, robot.vl, robot.vr, extra,
           tuple(sorted((k, v) for k, v in b.items()
                        if k != "timeout" and isinstance(v, (int, float, str)))),
           SPEC.maxVel, SPEC.trackWidth, tuple(SPEC.lateral.values()),
           tuple(SPEC.angular.values()))
    for used, took, state, path, poses in _motion_cache.get(key, ()):
        if timeout == used or (took < used and took < timeout):
            robot.x, robot.y, robot.th, robot.vl, robot.vr = state
            trace.extend(path)
            if Robot.recorder is not None:
                Robot.recorder.extend(poses)
            return took
    outer, Robot.recorder = Robot.recorder, []
    first = len(trace)
    try:
        took = run(robot, b, trace, *extra)
    finally:
        poses, Robot.recorder = Robot.recorder, outer
    if outer is not None:
        outer.extend(poses)
    if len(_motion_cache) >= MOTION_CACHE_MAX:
        _motion_cache.clear()
    _motion_cache.setdefault(key, []).append(
        (timeout, took, (robot.x, robot.y, robot.th, robot.vl, robot.vr),
         tuple(trace[first:]), tuple(poses)))
    return took


def sim_turn(robot, b, trace, targetHeading, swingSide=None, headings=None, log=None):
    """lemlib turnToHeading / swingToHeading. In-place turns drive the
    sides opposite; a swing holds one side still, so the robot pivots
    around that wheel and its centre travels an arc of trackWidth/2."""
    ang = PID(SPEC.angular)
    small = ExitCondition(SPEC.angular["smallErr"], SPEC.angular["smallTime"])
    large = ExitCondition(SPEC.angular["largeErr"], SPEC.angular["largeTime"])
    direction = b.get("direction", "AUTO")
    settled = 0
    t = 0
    while t < b["timeout"]:
        x, y, th = robot.pose()
        # A forced direction only matters for choosing which way round;
        # once nearly there, settle the shortest way so an overshoot
        # doesn't turn into another full revolution.
        if abs(angle_err(targetHeading, th)) < 10:
            direction = "AUTO"
        err = angle_err(targetHeading, th, direction)
        if abs(err) < b.get("earlyExitRange", 0):
            break
        if small.update(err, t) or large.update(err, t):
            break
        # This robot's angular exits are all 0 (never exit), so the real
        # turn runs to timeout while holding the heading. For the preview,
        # stop once it has plainly settled -- the shape is the same.
        settled = settled + 1 if abs(err) < 0.75 else 0
        if settled >= 15:
            break
        out = ang.update(err)
        out = max(-b["maxSpeed"], min(b["maxSpeed"], out))
        if abs(out) < b["minSpeed"]:
            out = math.copysign(b["minSpeed"], out)
        if swingSide == "LEFT":
            robot.step(0, -out)
        elif swingSide == "RIGHT":
            robot.step(out, 0)
        else:
            robot.step(out, -out)
        if log is not None:
            log.append((t, 0.0, out, (robot.vl + robot.vr) / 2, err))
        t += LOOP_S * 1000
        trace.append((robot.x, robot.y))
        if headings is not None:
            headings.append(robot.th)       # one per trace point: the footprint's rotation
    return t


# functions.cpp's swing turns (swingCore): keep these in step with the constants there.
SWING_FULL_RATE = 400.0     # deg/s at power 127
SWING_DECEL = 1000.0        # deg/s^2 the planned rate allows for stopping
SWING_K_RATE = 0.6
SWING_LOOKAHEAD = 0.08      # s: plans from where the heading will be by then (the drive lags)
SWING_K_STATIC = 12.0
SWING_DONE_DEG, SWING_DONE_RATE, SWING_DONE_MS = 1.0, 15.0, 60
SWING_NEAR_DEG = 20.0


def sim_swing(robot, b, trace, target, side, headings=None, log=None):
    """functions.cpp swingToHeading / swingToPoint: one side held, the other
    driven so the turn rate follows sqrt(2 * decel * degrees left) -- it
    slows in time to stop on the heading. `target(x, y, th)` is the heading
    to swing to (for a point it moves with the robot). Returns ms taken."""
    direction = b.get("direction", "AUTO")
    near = direction == "AUTO"
    maxSpeed = max(1.0, min(127.0, abs(b["maxSpeed"])))
    minSpeed = max(0.0, min(maxSpeed, abs(b.get("minSpeed", 0))))
    chained = minSpeed > 0
    maxRate, minRate = SWING_FULL_RATE * maxSpeed / 127, SWING_FULL_RATE * minSpeed / 127
    kV = 127 / SWING_FULL_RATE
    hist = [robot.th] * 4
    startErr = None
    settled = 0
    t = 0
    while t < b["timeout"]:
        x, y, th = robot.pose()
        tgt = target(x, y, th)
        if not near and abs(angle_err(tgt, th)) < SWING_NEAR_DEG:
            near = True
        err = angle_err(tgt, th, "AUTO" if near else direction)
        if startErr is None:
            startErr = err
        hist = hist[1:] + [th]
        rate = angle_err(hist[-1], hist[0]) / (3 * LOOP_S)
        if chained and (abs(err) < b.get("earlyExitRange", 0) or (err > 0) != (startErr > 0)):
            break
        if not chained:
            settled = settled + 1 if abs(err) < SWING_DONE_DEG and abs(rate) < SWING_DONE_RATE else 0
            if settled * LOOP_S * 1000 >= SWING_DONE_MS:
                break
        coming = max(0.0, math.copysign(1, err) * rate * SWING_LOOKAHEAD)
        want = min(maxRate, math.sqrt(2 * SWING_DECEL * max(0.0, abs(err) - 0.25 - coming)))
        if chained:
            want = max(want, minRate)
        want = math.copysign(want, err)
        out = kV * want + SWING_K_RATE * (want - rate)
        if abs(err) > SWING_DONE_DEG * 0.5:
            out += math.copysign(SWING_K_STATIC, err)
        out = max(-maxSpeed, min(maxSpeed, out))
        if side == "LEFT":
            robot.step(0, -out)
        else:
            robot.step(out, 0)
        if log is not None:
            log.append((t, 0.0, out, (robot.vl + robot.vr) / 2, err))
        t += LOOP_S * 1000
        trace.append((robot.x, robot.y))
        if headings is not None:
            headings.append(robot.th)
    return t


def sim_stall_reset(robot, b, trace):
    """A stallReset: to (x, y) on odometry -- simulated as a moveToPoint there at its max speed (the brain
    slows to minSpeed over the last foot) -- then the wall. The caller then snaps the robot to (x, y, theta),
    as the brain's setPose does. Returns the ms it took (the stall wait and the settle included)."""
    move = dict(b, minSpeed=0, earlyExitRange=0, decelRange=0,
                maxSpeed=max(10.0, min(127.0, abs(float(b.get("maxSpeed", STALL_RESET_SPEED))))))
    ms = sim_move_to_point(robot, move, trace)
    trace.append((b["x"], b["y"]))
    # on the wall: the stall has to last stallMs, then it settles (150 ms) and brakes
    return min(max(0, int(b.get("timeout", 2000))), ms + int(b.get("stallMs", 150)) + 300)


def straight_end(pose, b):
    """Where a driveStraight starting at `pose` ends: that far along (or back along) the heading."""
    d = abs(float(b["distance"])) * (1 if b.get("forwards", True) else -1)
    h = math.radians(pose[2])
    return pose[0] + math.sin(h) * d, pose[1] + math.cos(h) * d


def straight_to(pose, x, y):
    """(distance, forwards) of the driveStraight from `pose` that comes nearest to (x, y): the point is
    projected onto the heading line, so dragging can only lengthen, shorten or reverse it."""
    h = math.radians(pose[2])
    d = (x - pose[0]) * math.sin(h) + (y - pose[1]) * math.cos(h)
    return round(abs(d), 1), d >= 0


def sim_drive_straight(robot, b, trace, log=None):
    """A driveStraight: simulated as a moveToPoint to the spot that far along the heading."""
    x, y = straight_end(robot.pose(), b)
    move = dict(b, x=x, y=y, minSpeed=0, earlyExitRange=0, decelRange=0)
    return sim_move_to_point(robot, move, trace, log)


def simulate(blocks, start, logs=None, times=None, poses=None):
    """Runs the block list through the simulator from `start` = (x, y,
    theta). Returns, per block, (endPose, shape):
        ("trace", [(x, y), ...])          the path the robot centre takes
        ("turn", x, y, fromHdg, toHdg)    an in-place turn (drawn as an arc)
        ("swing", x, y, fromHdg, toHdg, trace, headings)  a swing: arc + the centre's
                                          path, and the heading at each point of it
        None                              nothing on the map (wait, ...)
    Each block starts where the previous one ended, so the shapes chain
    into the full route. With a list as `logs`, one entry per block is appended: the motion's
    per-loop samples (ms, forward power, turn power, speed in/s, error), [] for non-motions."""
    robot = Robot(*start)
    out = []
    for index, b in enumerate(blocks):
        k = b["kind"]
        shape = None
        dur = 0
        log = [] if logs is not None else None
        trace = [(robot.x, robot.y)]
        x0, y0, th0 = robot.pose()
        if poses is not None:       # one entry per block: the pose after every loop of it
            poses.append([])
            Robot.recorder = poses[-1]
        if k == "setPose":
            robot = Robot(b["x"], b["y"], b["theta"])
        elif k == "stallReset":
            dur = sim_stall_reset(robot, b, trace)
            robot = Robot(b["x"], b["y"], b["theta"])
            shape = ("trace", trace)
        elif k == "holdTurn":       # on the map: a turn on the spot
            turn = dict(b, direction="AUTO", minSpeed=0, earlyExitRange=0)
            dur = sim_turn(robot, turn, trace, b["theta"], None, None, log=log)
            shape = ("turn", x0, y0, th0, robot.th)
        elif k == "driveStraight":
            dur = sim_drive_straight(robot, b, trace, log)
            shape = ("trace", trace)
        elif k == "moveToPoint":
            run = sim_move_to_point
            dur = run(robot, b, trace, log) if log is not None \
                else _cached_motion(run, robot, b, trace)
            shape = ("trace", trace)
        elif k == "goToPin":        # face the pin, then a moveToPoint that stops `reach` short of it
            tx, ty, reach = b["x"], b["y"], b.get("reach", 0.0)
            dist = math.hypot(tx - x0, ty - y0)
            fwd = b.get("forwards", True)
            if fwd and reach > 0 and dist <= reach:
                pass                # the claw is already on the pin
            else:
                if fwd and reach > 0:
                    tx, ty = tx - (tx - x0) / dist * reach, ty - (ty - y0) / dist * reach
                    turnT = sim_turn(robot, dict(b, direction="AUTO", minSpeed=0, earlyExitRange=0,
                                                 timeout=1000),
                                     trace, heading_to(x0, y0, b["x"], b["y"]), None, None, log=log)
                else:
                    turnT = 0
                moveLog = [] if log is not None else None
                dur = turnT + sim_move_to_point(robot, dict(b, x=tx, y=ty, minSpeed=0,
                                                            earlyExitRange=0), trace, moveLog)
                if log is not None:
                    log.extend((row[0] + turnT,) + row[1:] for row in moveLog)
            shape = ("trace", trace)
        elif k in EXPANDED:
            subTimes = []
            sub = expand_block(b, robot.pose(), follow_up(blocks, index),
                               claw_left_open(blocks[:index]))
            res = simulate(sub, robot.pose(), times=subTimes)
            for _pose, sh in res:
                if sh and sh[0] in ("trace", "swing"):
                    trace.extend(sh[1] if sh[0] == "trace" else sh[5])
            if res:
                robot = Robot(*res[-1][0])
            dur = sum(subTimes)
            shape = ("trace", trace)
        elif k == "moveToPose":
            dur = sim_move_to_pose(robot, b, trace, log) if log is not None \
                else _cached_motion(sim_move_to_pose, robot, b, trace)
            shape = ("trace", trace)
        elif k in ("turnToHeading", "turnToPoint", "swingToHeading", "swingToPoint"):
            if k.endswith("Heading"):
                target = b["theta"]
            else:
                target = heading_to(x0, y0, b["x"], b["y"], b.get("forwards", True)) \
                    if (b["x"], b["y"]) != (x0, y0) else th0
            swingSide = b.get("side") if k.startswith("swing") else None
            heads = [th0]
            if swingSide:       # a swing also hands back its headings, so it is always run
                if k == "swingToPoint":
                    fwd = b.get("forwards", True)
                    aim = lambda x, y, th, px=b["x"], py=b["y"], fwd=fwd:                         heading_to(x, y, px, py, fwd) if math.hypot(px - x, py - y) >= 0.5 else th
                else:
                    aim = lambda x, y, th, tgt=target: tgt
                dur = sim_swing(robot, b, trace, aim, swingSide, heads, log)
            elif log is not None:
                dur = sim_turn(robot, b, trace, target, swingSide, heads, log)
            else:
                dur = _cached_motion(sim_turn, robot, b, trace, target)
            if swingSide:
                shape = ("swing", x0, y0, th0, robot.th, trace, heads)
            else:
                shape = ("turn", x0, y0, th0, robot.th)
        if poses is not None:
            Robot.recorder = None
        out.append((robot.pose(), shape))
        if times is not None:
            times.append(dur)
        if logs is not None:
            logs.append(log)
    return out


PLAN_CTX = {"size": SPEC.size, "avoid": True, "exit": 6.0, "auto": True,
            "front": SPEC.length / 2, "back": SPEC.length / 2, "claw": "FRONT",
            "pinSensor": True}
# ^ what an expansion needs from the window: the robot's (length, width), whether goals are avoided,
#   the early-exit range of a smooth turn, whether timeouts are picked automatically. The window
#   refreshes it before it simulates, uploads or exports.

TIMED_KINDS = MOTIONS | {"goToPin"}     # the blocks whose timeout the planner can work out


TIMEOUT_SPARE, TIMEOUT_EXTRA_MS = 1.35, 300     # room on top of how long a move should take
TIMEOUT_MIN_MS, TIMEOUT_MAX_MS = 500, 10000


def auto_timeout_ms(b, pose):
    """A timeout that suits block `b` started from `pose`: how long it should take on the real
    robot, with 35% to spare and 300 ms on top, to the next 50 ms (500 ms .. 10 s). How long it
    should take is the simulated time, stretched by how much slower the robot has been timed than
    the simulator (drive_scale), the same as the time estimate; never shortened by it, as a
    timeout that is too short stops the robot on the way. The block is simulated with a very long
    timeout so a too-short current one can't cut the measurement."""
    times = []
    simulate([dict(b, timeout=12000)], pose, times=times)
    real = times[0] * max(1.0, drive_scale()) + MOTION_OVERHEAD_S * 1000.0
    ms = math.ceil((real * TIMEOUT_SPARE + TIMEOUT_EXTRA_MS) / 50.0) * 50
    return int(max(TIMEOUT_MIN_MS, min(TIMEOUT_MAX_MS, ms)))


def claw_end(ctx=None):
    """"front" or "back": the end of the robot the claw is on, which a Shoot at goal puts to the
    goal. It is a setting of the robot (the window's Robot tab), not of any one block."""
    return "back" if (ctx or PLAN_CTX).get("claw") == "BACK" else "front"


CLAW_SIDES = ["FRONT", "BACK"]
# kept in a file: a rear claw quietly turning back into a front one would drive every shot in
# the wrong way round
ROBOT_SETTINGS_FILE = os.path.join(HERE, "robot_settings.json")


def _robot_settings():
    try:
        with open(ROBOT_SETTINGS_FILE, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _save_robot_setting(key, value):
    write_text_atomic(ROBOT_SETTINGS_FILE,
                      json.dumps(dict(_robot_settings(), **{key: value}), indent=2))


def load_claw_side():
    side = _robot_settings().get("clawSide")
    return side if side in CLAW_SIDES else "FRONT"


def save_claw_side(side):
    _save_robot_setting("clawSide", side)


def pin_uses_sensor(b):
    """Whether goToPin `b` watches the claw sensor (VL53L0X): only when the block allows it AND the robot
    has one ("robot has the claw pin sensor" in the planner). Without it the pin is taken on odometry
    alone: drive to the spot, close the claw there."""
    return bool(b.get("useIR", True)) and bool(PLAN_CTX.get("pinSensor", True))


def load_pin_sensor():
    """Does the robot have the claw's pin sensor (the VL53L0X)? It does unless told otherwise."""
    return _robot_settings().get("pinSensor") is not False


def save_pin_sensor(fitted):
    _save_robot_setting("pinSensor", bool(fitted))


def load_save_log():
    """Whether the robot records its runs and sends the log back. It does unless told otherwise."""
    return _robot_settings().get("saveLog") is not False


def save_save_log(on):
    _save_robot_setting("saveLog", bool(on))


PLAN_CTX["claw"] = load_claw_side()
PLAN_CTX["pinSensor"] = load_pin_sensor()


def shoot_standoff(b, size, edge=None):
    """Robot centre to goal centre for a shot: its claw end (`edge` inches from the odometry
    centre -- half the length unless measured) at the goal's edge, then driven `push` inches
    further in, so it presses on the goal."""
    edge = PLAN_CTX.get(claw_end(), size[0] / 2.0) if edge is None else edge
    return max(1.0, edge + GOAL_R - float(b.get("push", GOAL_PRESS_IN)))


PIN_LEVEL_NAME = "Level1"


def pin_level():
    """The lift level a Shoot at goal on a pin goes to before it opens the claw."""
    return PIN_LEVEL_NAME if PIN_LEVEL_NAME in LIFT_LEVELS else DEFAULT_LIFT_LEVEL


def shoot_level(b):
    """The lift level a Shoot at goal sends the lift to, or None if it leaves the lift alone."""
    if b.get("isPin") == "YES":         # a pin: always the first level, whatever shootLevel says
        return pin_level()
    return b["shootLevel"] if b["shootLevel"] != "CURRENT" else None


def lift_on_way_problem(b):
    """Why a Shoot at goal that asks to raise the lift on the way can't, or None if it can (or
    doesn't ask). Raising early means telling the robot the level twice -- as it sets off, then
    again to wait for it -- and every time it is told, it runs the level's arrival combo."""
    if b.get("liftOnWay") != "YES":
        return None
    level = shoot_level(b)
    if level is None:
        return "shootLevel is CURRENT, so there is no level to raise to"
    if COMBO_LEVELS is None:
        return "lift_tuning.json can't be read to check the level for an arrival combo"
    if level in COMBO_LEVELS:
        return f"{level} has an arrival combo, which would run twice"
    return None


# Smoothing a Shoot at goal: like smoothing round the pins, every change is tried on the exact moves
# and kept only if the simulated robot does no worse.
SHOT_SMOOTH_IN, SHOT_SMOOTH_DEG = 0.75, 1.5     # how much less exactly it may end up
SHOT_GOAL_ROOM = 1.0            # another goal may come no nearer than this (or than before)
SHOT_SQUARE_DEG = 12.0          # near enough to touch the target, it must be facing it this well
_shot_smooth_cache = {}
BLEND_MAX_OFF_IN = 1.5          # how far off the shooting spot a rounded way in may end


# A robot that starts against a wall brushes it getting away, whichever way it goes -- the stop
# and turn moves too. How much differs by tenths of an inch with a hair's change of start, so a
# smooth way gets this much more than they take there, not PIN_SMOOTH_WALL.
SHOT_AT_WALL_IN = 0.5           # the robot's body this near a wall as it starts is against it
SHOT_AT_WALL_SLACK = 0.5


def _shot_wall_slack(pose, front, back, width):
    """How much further past a wall than the stop and turn moves a smooth shot may take a
    corner, started from `pose`."""
    reach = _over_wall(pose[0], pose[1], math.radians(pose[2]), (2 * back, width))
    ahead = _over_wall(pose[0], pose[1], math.radians(pose[2]), (2 * front, width))
    return SHOT_AT_WALL_SLACK if max(reach, ahead) > -SHOT_AT_WALL_IN else PIN_SMOOTH_WALL


def _judge_shot(seq, pose, goal, others, front, back, width, forwards):
    """(end pose, gaps to the other goals, past the walls, worst aim while close enough to touch
    the target, seconds)."""
    poses = []
    try:
        sim = simulate(seq, tuple(pose), poses=poses)
    finally:
        Robot.recorder = None
    frames = [p for seen in poses for p in seen]
    askew = 0.0
    reach = (front if forwards else back) + GOAL_R + 0.5
    for x, y, th in frames:
        if math.hypot(goal[0] - x, goal[1] - y) <= reach:
            aim = heading_to(x, y, goal[0], goal[1], forwards)
            askew = max(askew, abs(angle_err(aim, th)))
    return (sim[-1][0], _pin_gaps(frames, others, front, back, width),
            _past_wall(frames, front, back, width), askew, estimate_seconds(seq, pose)[0])


def _smooth_shot(seq, pose, goal, ctx, forwards):
    """`seq`, the exact stop-and-turn moves of a Shoot at goal, made to flow: curving into the
    goal instead of stopping to turn beside it, leaving out turns the next drive can steer, and
    handing over early. The last turn at the goal, which is the aim for the shot, and the drive
    into the goal itself are never hurried."""
    width = ctx["size"][1]
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    key = json.dumps([seq, [round(v, 2) for v in pose], goal, front, back, width, forwards,
                      bool(ctx.get("auto", True)), drive_scale()])
    if key in _shot_smooth_cache:
        return copy.deepcopy(_shot_smooth_cache[key])
    others = [(x, y) for x, y, _c in GOALS if math.hypot(x - goal[0], y - goal[1]) > 1.0]
    judge = lambda s: _judge_shot(s, pose, goal, others, front, back, width, forwards)
    best = [dict(s, timeout=8000) if s["kind"] in TIMED_KINDS else dict(s) for s in seq]
    exact = judge(best)
    took = exact[4]

    def as_good(got):
        (x, y, th), (ex, ey, eth) = got[0], exact[0]
        return math.hypot(x - ex, y - ey) <= SHOT_SMOOTH_IN \
            and abs(angle_err(eth, th)) <= SHOT_SMOOTH_DEG \
            and all(g >= min(was, GOAL_R + SHOT_GOAL_ROOM) - 0.05
                    for g, was in zip(got[1], exact[1])) \
            and got[2] <= exact[2] + PIN_SMOOTH_WALL \
            and got[3] <= max(exact[3], SHOT_SQUARE_DEG)

    def attempt(trial):
        nonlocal best, took
        got = judge(trial)
        if got[4] < took - 0.01 and as_good(got):
            best, took = trial, got[4]
            return True
        return False

    def drives():
        return [i for i, s in enumerate(best) if s["kind"] == "moveToPoint"]

    def curve_in():
        """Drive to the point beside the goal, turn, drive in -> flow past it on one curve."""
        moves = drives()
        if len(moves) < 2:
            return
        out, into = moves[-2], moves[-1]
        stand = (best[into]["x"], best[into]["y"])
        face = round(heading_to(stand[0], stand[1], goal[0], goal[1]), 2)  # which way it travels
        heading = face if forwards else (face + 180.0) % 360.0
        curve = new_block("moveToPose", x=stand[0], y=stand[1], theta=round(heading, 2),
                          forwards=forwards, lead=SMOOTH_LEAD, timeout=8000)
        for speed, early in (SMOOTH_LINE_UP, SMOOTH_BACK_OUT, (60.0, 8.0)):
            line = dict(best[out], minSpeed=speed, earlyExitRange=early)
            if attempt(best[:out] + [line, best[out + 1], curve] + best[into + 1:]):
                return

    curve_in()
    turning = ("turnToPoint", "turnToHeading")
    i = 0
    while i < len(best):
        s = best[i]
        turns = [t for t in best if t["kind"] == "turnToPoint"]
        if s["kind"] in turning and not (turns and s is turns[-1]):
            if attempt(best[:i] + best[i + 2:]):        # left out: the drive after it steers
                continue
            attempt(best[:i] + [dict(s, minSpeed=SMOOTH_TURN[0], earlyExitRange=SMOOTH_TURN[1])]
                    + best[i + 1:])
        elif s["kind"] == "moveToPoint" and s["earlyExitRange"] == 0 and i != drives()[-1]:
            for speed, early in (SMOOTH_LINE_UP, SMOOTH_BACK_OUT, (30.0, 2.0)):
                flowing = dict(s, minSpeed=speed, earlyExitRange=early)
                if attempt(best[:i] + [flowing] + best[i + 1:]):
                    break
        i += 1

    out = copy.deepcopy(best)
    p = tuple(pose)
    for s in out:
        if s["kind"] in TIMED_KINDS:
            if ctx.get("auto", True):
                s["timeout"] = auto_timeout_ms(s, p)
            elif s["timeout"] == 8000:
                s["timeout"] = new_block(s["kind"])["timeout"]
        p = simulate([s], p)[0][0]
    if not as_good(judge(out)):     # a real timeout cut something short: keep the exact moves
        out = None
    if len(_shot_smooth_cache) > 200:
        _shot_smooth_cache.clear()
    _shot_smooth_cache[key] = copy.deepcopy(out)
    return out


# Arriving at the goal. Driving to the approach point and then turning there rolls a little past
# the straight line in, and the robot comes back onto it: a hook. One curve that ends already
# facing the goal has nothing to come back from.
CURVE_LEADS = (0.5, 0.65, 0.35)     # how wide the curve is tried, best first on the user's route
CURVE_OVER_IN = 0.25                # how far it may swing across the line into the goal
CURVE_END_IN, CURVE_AIM_DEG = 0.75, 1.5     # how much less exactly it may end up
CURVE_GOAL_AIM_DEG = 1.0            # and it must point at the goal this well (or as well as before)
# A Shoot at goal also tries wider curves, and rolling straight off first, without stopping: a robot
# that starts against a wall would swing a corner into it if it curved straight away.
SHOT_LEADS = CURVE_LEADS + (0.75, 0.8, 0.7)
SHOT_ROLL_OUTS = (None, (3.0, 60.0, 3.0), (6.0, 60.0, 3.0))     # (inches, minSpeed, early exit in)
_curve_cache = {}
# Where one curve can't do it -- mostly into a corner, which is come at from the far side -- a Shoot
# at goal swings wide instead: through a point without stopping there, then one curve in. The point
# is tried round the goal from the approach point, and further out than it.
SWING_ROUND_DEG = (0.0, -20.0, 20.0, -35.0, 35.0, -50.0, 50.0)
SWING_OUT_IN = (0.0, 3.0, 6.0)
SWING_HANDOVERS = ((60.0, 4.0), (60.0, 7.0))        # (minSpeed, early exit in) at that point
SWING_LEADS = (0.65, 0.5)
# Round the far side of a goal one point isn't enough: then the route's own point before the
# approach is rolled through too, tried this much further from the goal.
SWING_LEAD_IN_IN = (3.0, 0.0, 6.0)
SWING_TWO_OUT_IN = (0.0, 3.0)       # ...with fewer places for the second point: that search is big
SWING_NEAR_MS = 150.0               # once one is found, only ones that may be as quick are checked


def stops_short(seq):
    """How many times the robot comes to rest in `seq` before its last movement."""
    moving = [s for s in seq if s["kind"] in TIMED_KINDS]
    return sum(not (s.get("minSpeed", 0) > 0 and s.get("earlyExitRange", 0) > 0)
               for s in moving[:-1])


def _swing_into_goal(seq, pose, goal, ctx, forwards, plain, judge_end):
    """The quickest way to swing wide into `goal` that arrives as exactly as `plain` (the stop and
    turn moves) does, as (seq, seconds), or None. `seq` is what it has to beat. `judge_end` says
    how long a whole sequence takes if it is safe and arrives well, else None."""
    drives = [i for i, s in enumerate(plain) if s["kind"] == "moveToPoint"]
    if len(drives) < 2:
        return None
    at, into = drives[-2], drives[-1]
    pre = (plain[at]["x"], plain[at]["y"])
    stand = (plain[into]["x"], plain[into]["y"])
    toward = heading_to(stand[0], stand[1], goal[0], goal[1])
    heading = round(toward if forwards else (toward + 180.0) % 360.0, 2)
    end = next((i for i in range(into, len(plain)) if plain[i]["kind"] in
                ("liftToLevel", "liftWait", "shootToGoal", "claw")), len(plain))
    want = simulate(plain, tuple(pose))[-1][0]
    around, out = heading_to(goal[0], goal[1], pre[0], pre[1]), math.dist(goal, pre)
    limit = plain[into]["maxSpeed"]
    clamp = lambda v: max(-FIELD_LIMIT, min(FIELD_LIMIT, v))
    best, took = None, estimate_seconds(seq, pose)[0]
    spent = []
    simulate(seq, tuple(pose), times=spent)
    budget = sum(spent)             # how long what it has to beat spends moving

    def rolled(x, y, speed, early):
        return [new_block("moveToPoint", x=round(clamp(x), 1), y=round(clamp(y), 1),
                          minSpeed=speed, earlyExitRange=early, maxSpeed=limit, timeout=3000),
                new_block("waitUntilDone")]

    passes = [(at, None)]           # (the move in `plain` it takes over from, a point before)
    if len(drives) > 2:
        wp = plain[drives[-3]]
        far = math.dist(goal, (wp["x"], wp["y"])) or 1.0
        passes += [(drives[-3], (wp["x"] + (wp["x"] - goal[0]) / far * d,
                                 wp["y"] + (wp["y"] - goal[1]) / far * d))
                   for d in SWING_LEAD_IN_IN]
    for cut, lead_in in passes:
        if lead_in is not None and best is not None and not stops_short(best):
            break                   # one point did it
        begin = simulate(plain[:cut], tuple(pose))[-1][0] if cut else tuple(pose)
        for turn, extra, (speed, early), lead in itertools.product(
                SWING_ROUND_DEG, SWING_OUT_IN if lead_in is None else SWING_TWO_OUT_IN,
                SWING_HANDOVERS, SWING_LEADS):
            a = math.radians(around + turn)
            way = rolled(*lead_in, speed, early) if lead_in is not None else []
            way += rolled(goal[0] + math.sin(a) * (out + extra),
                          goal[1] + math.cos(a) * (out + extra), speed, early)
            way += [new_block("moveToPose", x=stand[0], y=stand[1], theta=heading,
                              forwards=forwards, lead=lead, maxSpeed=limit, timeout=3000),
                    new_block("waitUntilDone")]
            # cheap first: most don't finish in the right place, or are no quicker
            spent = []
            x, y = simulate(plain[:cut] + way, tuple(pose), times=spent)[-1][0][:2]
            if math.hypot(x - want[0], y - want[1]) > CURVE_END_IN + 0.5 or sum(spent) > budget:
                continue
            aimed = way + [new_block("turnToPoint", x=goal[0], y=goal[1], forwards=forwards,
                                     timeout=1000), new_block("waitUntilDone")]
            for tried in (way, aimed):
                trial = copy.deepcopy(plain[:cut] + tried + plain[end:])
                p = begin
                for step in trial[cut:cut + len(tried):2]:
                    if ctx.get("auto", True):
                        step["timeout"] = auto_timeout_ms(step, p)
                    else:
                        step["timeout"] = new_block(step["kind"])["timeout"]
                    p = simulate([step], p)[0][0]
                got = judge_end(trial)
                if got is not None:
                    if got < took - 0.05:
                        best, took = trial, got
                        budget = min(budget, sum(spent) + SWING_NEAR_MS)
                    break               # it aims without the turn: don't add one
    return (best, took) if best is not None else None


def overshoot_in(frames, goal, stand):
    """How far the robot swings across the straight line from `stand` to `goal`, to the side
    away from where it came from, over `frames` [(x, y, heading), ...]."""
    ux, uy = goal[0] - stand[0], goal[1] - stand[1]
    length = math.hypot(ux, uy) or 1.0
    sides = [(y - goal[1]) * ux / length - (x - goal[0]) * uy / length for x, y, _th in frames]
    came = next((v for v in sides if abs(v) > 2.0), 0.0)
    return max([0.0] + [-v * math.copysign(1.0, came) for v in sides]) if came else 0.0


def _curve_to_goal(seq, pose, goal, ctx, forwards, first=0, pins=(), leads=CURVE_LEADS,
                   roll_outs=(None,), plain=None):
    """`seq` with the way in to the goal (drive to the approach point, turn, drive in, turn)
    driven as one curve from the move before, if the simulator says that arrives as well, hits
    nothing more and swings no further past the line in. `first`: where the way to the goal
    begins. Otherwise `seq` as it was. Given `plain`, the stop-and-turn moves, a way that still
    stops before the goal is also tried as a wide swing (see _swing_into_goal)."""
    end = next((i for i in range(first, len(seq))
                if seq[i]["kind"] in ("liftToLevel", "liftWait", "shootToGoal", "claw")
                and seq[i].get("waitLift", "YES") == "YES"), len(seq))
    moves = [i for i in range(first, end) if seq[i]["kind"] in ("moveToPoint", "moveToPose")]
    if len(moves) < 2:
        return seq
    out, into = moves[-2], moves[-1]
    width = ctx["size"][1]
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    key = repr((seq, tuple(pose), goal, front, back, width, forwards, first, list(pins),
                bool(ctx.get("auto", True)), drive_scale(), leads, roll_outs, plain))
    if key in _curve_cache:
        return copy.deepcopy(_curve_cache[key])
    stand = (seq[into]["x"], seq[into]["y"])
    toward = heading_to(stand[0], stand[1], goal[0], goal[1])       # the way it travels in
    heading = round(toward if forwards else (toward + 180.0) % 360.0, 2)
    others = [(x, y) for x, y, _c in GOALS if math.hypot(x - goal[0], y - goal[1]) > 1.0]

    def judge(s):
        got = _judge_shot(s, pose, goal, others, front, back, width, forwards)
        poses = []
        try:
            simulate(s, tuple(pose), poses=poses)
        finally:
            Robot.recorder = None
        frames = [p for part in poses[first:] for p in part]
        every = [p for part in poses for p in part]
        return got, overshoot_in(frames, goal, stand), _pin_gaps(every, list(pins), front, back,
                                                                 width)

    def aim_off(end_pose):         # how far from pointing the right end at the goal
        x, y, th = end_pose
        return abs(angle_err(heading_to(x, y, goal[0], goal[1], forwards), th))

    was, was_over, was_gaps = judge(seq)
    # only a shot passes `plain`; a Go to matchload keeps the strict wall limit
    slack = PIN_SMOOTH_WALL if plain is None else _shot_wall_slack(pose, front, back, width)
    best, best_score = seq, None
    if was_over > CURVE_OVER_IN or any(seq[i]["kind"].startswith("turn") for i in range(out, end)):
        begin = simulate(seq[:out], tuple(pose))[-1][0] if out else tuple(pose)
        for roll, lead, aim_turn in ((r, ld, a) for r in roll_outs for ld in leads
                                     for a in (False, True)):   # with no turn at the end, if it can
            limit = seq[into]["maxSpeed"]
            curve = new_block("moveToPose", x=stand[0], y=stand[1], theta=heading,
                              forwards=forwards, lead=lead, maxSpeed=limit, timeout=8000)
            way = [curve, new_block("waitUntilDone")]
            if roll:        # straight on the way it already points, handing over on the move
                length, speed, early = roll
                along = math.radians(begin[2])
                reach = (length + early) * (1.0 if forwards else -1.0)
                line = new_block("moveToPoint", x=round(begin[0] + math.sin(along) * reach, 1),
                                 y=round(begin[1] + math.cos(along) * reach, 1),
                                 forwards=forwards, minSpeed=speed, earlyExitRange=early,
                                 maxSpeed=limit, timeout=8000)
                way = [line, new_block("waitUntilDone")] + way
            tail = [dict(s) for s in seq[into + 2:end]]
            if not aim_turn:
                tail = [s for s in tail if s["kind"] not in ("turnToPoint", "waitUntilDone")]
            trial = seq[:out] + way + tail + seq[end:]
            p = begin
            for step in way[::2]:
                if ctx.get("auto", True):
                    step["timeout"] = auto_timeout_ms(step, p)
                else:
                    step["timeout"] = new_block(step["kind"])["timeout"]
                p = simulate([step], p)[0][0]
            got, over, gaps = judge(trial)
            (x, y, th), (ex, ey, eth) = got[0], was[0]
            if over > CURVE_OVER_IN or math.hypot(x - ex, y - ey) > CURVE_END_IN \
                    or abs(angle_err(eth, th)) > CURVE_AIM_DEG \
                    or aim_off(got[0]) > max(CURVE_GOAL_AIM_DEG, aim_off(was[0])) \
                    or any(g < min(w, GOAL_R + SHOT_GOAL_ROOM) - 0.05
                           for g, w in zip(got[1], was[1])) \
                    or got[2] > was[2] + slack \
                    or got[3] > max(was[3], SHOT_SQUARE_DEG) \
                    or any(g < min(w, PIN_SMOOTH_ROOM) - 0.05 for g, w in zip(gaps, was_gaps)):
                continue
            if got[4] > was[4] + 0.05 and over > was_over - 0.2:
                continue                    # slower, and no straighter: not worth it
            if best_score is None or got[4] < best_score:
                best, best_score = trial, got[4]
    if plain is not None and stops_short(best):
        goal_was, wall_was = was[1], was[2]

        def judge_end(trial):
            got = _judge_shot(trial, pose, goal, others, front, back, width, forwards)
            (x, y, th), (ex, ey, eth) = got[0], was[0]
            # a swing comes past the goal at an angle, so it gets no allowance for being askew
            if math.hypot(x - ex, y - ey) > CURVE_END_IN                     or abs(angle_err(eth, th)) > CURVE_AIM_DEG                     or aim_off(got[0]) > max(CURVE_GOAL_AIM_DEG, aim_off(was[0]))                     or any(g < min(w, GOAL_R + SHOT_GOAL_ROOM) - 0.05
                           for g, w in zip(got[1], goal_was))                     or got[2] > wall_was + slack or got[3] > SHOT_SQUARE_DEG:
                return None
            return got[4]

        swung = _swing_into_goal(best, pose, goal, ctx, forwards, plain, judge_end)
        if swung is not None:
            best = swung[0]
    if len(_curve_cache) > 200:
        _curve_cache.clear()
    _curve_cache[key] = copy.deepcopy(best)
    return best


POINT_REACH = (0.3, 0.45, 0.6, 0.75, 0.9, 1.1)   # how far the line runs straight in (x distance)
POINT_SPEEDS = (60, 40)                          # minSpeed through the points: the faster is tried too
POINT_LEAD_IN = (None, 5.0)                      # an extra point this far short, to straighten up
POINT_BACK_EXTRA = (0.0, 3.0, 6.0)               # a leg that starts by reversing: this much further
POINT_BACK_ACROSS = (0.0, 3.0, -3.0)             # ...and this far to one side
POINT_OFF_IN = 1.5                               # how far off the spot it may arrive
ARC_OUT = (0.15, 0.3, 0.45)                      # arcs: how far it keeps its heading (x distance)
ARC_IN = (0.2, 0.35, 0.5, 0.7)                   # ...and how straight it comes in at the end
ARC_SPACING = (6.0, 8.0, 11.0)                   # inches between the points along an arc
ARC_SQUARE_DEG = 25.0                            # arriving this far off, one short turn squares it
HOOK_RATIO = 1.6                                 # a way this much longer than the shortest is a hook
POINT_AIM_DEG = 5.0                              # ...and how far off the wanted heading
_points_cache = {}


def points_only_way(pose, stand, want, ctx, forwards, goal, exit_range, via=(), back=None,
                    top=127.0, limit=None):
    """The fastest way from `pose` to `stand`, ending on heading `want`, made of moveToPoints alone,
    every one but the last handing over early. `via`: points it must pass first (round goals).
    `back`: None, or the least it must reverse straight off before anything else. `limit`: the most
    harm (see _harm) allowed. None when the simulator finds no such way."""
    key = repr((tuple(round(v, 1) for v in pose), tuple(stand), round(want, 1), forwards, goal,
                exit_range, tuple(via), back, top, limit, sorted(ctx.items()), GOALS))
    if key in _points_cache:
        return copy.deepcopy(_points_cache[key])
    x0, y0 = via[-1] if via else (pose[0], pose[1])
    facing = want if forwards else (want + 180.0) % 360.0        # the way it travels as it arrives
    ux, uy = -math.sin(math.radians(facing)), -math.cos(math.radians(facing))   # stand -> back out
    h = math.radians(pose[2])
    reach_cap = max(8.0, min(40.0, math.dist((x0, y0), stand)))
    clamp = lambda v: max(-FIELD_LIMIT, min(FIELD_LIMIT, v))

    def move(p, ahead, speed=0, early=0.0):
        return [new_block("moveToPoint", x=round(clamp(p[0]), 1), y=round(clamp(p[1]), 1),
                          forwards=ahead, maxSpeed=top, minSpeed=min(speed, top),
                          earlyExitRange=early, timeout=6000),
                new_block("waitUntilDone")]

    starts = [None]
    if back is not None:
        sign = -1.0 if forwards else 1.0            # reverse of the way the leg then drives
        starts = []
        for extra in POINT_BACK_EXTRA:
            for across in POINT_BACK_ACROSS:
                far = back + extra
                starts.append((pose[0] + sign * math.sin(h) * far + math.cos(h) * across,
                               pose[1] + sign * math.cos(h) * far - math.sin(h) * across))
    found = []
    for start in starts:
        if start is not None:
            x0, y0 = via[-1] if via else start
            reach_cap = max(8.0, min(40.0, math.dist((x0, y0), stand)))
        for reach in POINT_REACH:
            mid = (stand[0] + ux * reach_cap * reach, stand[1] + uy * reach_cap * reach)
            for lead_in in POINT_LEAD_IN:
                for speed in POINT_SPEEDS:
                    seq = []
                    if start is not None:
                        seq += move(start, not forwards, speed, exit_range)
                    for p in via:
                        seq += move(p, forwards, speed, exit_range)
                    seq += move(mid, forwards, speed, exit_range)
                    if lead_in:
                        seq += move((stand[0] + ux * lead_in, stand[1] + uy * lead_in), forwards,
                                    speed, 3.0)
                    seq += move(stand, forwards)
                    times = []
                    end = simulate(seq, pose, times=times)[-1][0]
                    off = math.dist(end[:2], stand)
                    aim = abs(angle_err(want, end[2]))
                    if off <= POINT_OFF_IN and aim <= POINT_AIM_DEG:
                        found.append((sum(times), aim, off, len(found), seq))
        # a smooth arc: leave along the heading the robot has, come in along the wanted one
        x1, y1 = via[-1] if via else (start if start is not None else (pose[0], pose[1]))
        travel = math.radians(pose[2] if forwards else pose[2] + 180.0)
        far = math.dist((x1, y1), stand)
        if far < 6.0:
            continue
        for out in ARC_OUT:
            c1 = (x1 + math.sin(travel) * far * out, y1 + math.cos(travel) * far * out)
            for inn in ARC_IN:
                c2 = (stand[0] + ux * far * inn, stand[1] + uy * far * inn)

                def at(t):
                    a, b, c, e = (1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3
                    return (a * x1 + b * c1[0] + c * c2[0] + e * stand[0],
                            a * y1 + b * c1[1] + c * c2[1] + e * stand[1])

                fine = [at(i / 80.0) for i in range(81)]
                if any(abs(q[0]) > FIELD_LIMIT or abs(q[1]) > FIELD_LIMIT for q in fine):
                    continue
                steps = [math.dist(fine[i], fine[i + 1]) for i in range(80)]
                length = sum(steps)
                for spacing in ARC_SPACING:
                    count = max(2, int(round(length / spacing)))
                    points, walked, n = [], 0.0, 1
                    for i in range(80):
                        walked += steps[i]
                        if n < count and walked >= length * n / count:
                            points.append(fine[i + 1])
                            n += 1
                    points = [q for q in points if math.dist(q, stand) > exit_range + 1.0
                              and math.dist(q, (x1, y1)) > 3.0]
                    for speed in POINT_SPEEDS:
                        seq = []
                        if start is not None:
                            seq += move(start, not forwards, speed, exit_range)
                        for q in list(via) + points:
                            seq += move(q, forwards, speed, exit_range)
                        seq += move(stand, forwards)
                        times = []
                        end = simulate(seq, pose, times=times)[-1][0]
                        if math.dist(end[:2], stand) > POINT_OFF_IN:
                            continue
                        aim = abs(angle_err(want, end[2]))
                        if aim > ARC_SQUARE_DEG:
                            continue
                        if aim > POINT_AIM_DEG:         # nearly there: one short turn squares it up
                            seq += [new_block("turnToHeading", theta=round(want % 360.0, 2),
                                              timeout=6000), new_block("waitUntilDone")]
                            times = []
                            end = simulate(seq, pose, times=times)[-1][0]
                            if math.dist(end[:2], stand) > POINT_OFF_IN \
                                    or abs(angle_err(want, end[2])) > POINT_AIM_DEG:
                                continue
                        found.append((sum(times), abs(angle_err(want, end[2])),
                                      math.dist(end[:2], stand), len(found), seq))

    def driven(seq):            # how far the robot's centre travels
        total = 0.0
        for _p, shape in simulate(seq, pose):
            if shape and shape[0] == "trace" and len(shape[1]) > 1:
                total += sum(math.dist(shape[1][i], shape[1][i + 1]) for i in range(len(shape[1]) - 1))
        return total

    best = None
    shortest = None
    for *_score, seq in sorted(found):          # the fastest that touches nothing it shouldn't
        if limit is not None and _harm(seq, pose, ctx, (goal,)) > limit:
            continue
        length = driven(seq)
        if shortest is None:
            shortest = min(driven(s[-1]) for s in found)
        if length > shortest * HOOK_RATIO + 4.0:     # a loop round, while a tighter way exists
            continue
        best = seq
        break
    if len(_points_cache) > 300:
        _points_cache.clear()
    _points_cache[key] = copy.deepcopy(best)
    return best


def _auto_times(seq, pose, ctx):
    if ctx.get("auto", True):
        p = tuple(pose)
        for sub in seq:
            if sub["kind"] in TIMED_KINDS:
                sub["timeout"] = auto_timeout_ms(sub, p)
            p = simulate([sub], p)[0][0]


def _own_timeouts(seq, b):
    """The block's own limits on its drives (0 = automatic): matchTimeout for each drive to the
    matchload, goalTimeout for each from there (or from the start, for a Shoot at goal) to the shot.
    The short drive backing off the goal after a shot stays automatic."""
    to_match, to_goal = int(b.get("matchTimeout", 0) or 0), int(b.get("goalTimeout", 0) or 0)
    picks = [i for i, s in enumerate(seq) if s["kind"] == "pinPickup"]
    shot = next((i for i, s in enumerate(seq) if s["kind"] == "shootToGoal"), len(seq))
    for i, s in enumerate(seq):
        if s["kind"] not in MOTIONS or i > shot:
            continue
        limit = to_match if picks and i < picks[0] else to_goal
        if limit > 0:
            s["timeout"] = limit
    return seq


def _matchload_points_only(seq, b, pose, ctx, goal):
    """Go to matchload with each leg's moves replaced by moveToPoints alone (see points_only_way):
    in to the matchload, and from it back and round to the goal. What happens on the way (the lift,
    the waits) stays where it was. A leg with no such way keeps the moves it had."""
    if b.get("getPinFromIntake") or b.get("avoidPins") or ctx.get("quick") \
            or not b.get("smoothMotion", True):
        return seq
    exit_range = float(ctx["exit"])
    sx, sy, square, _into = matchload_pose(b, ctx)
    front = matchload_end(b, ctx) == "front"
    end = claw_end(ctx)
    standoff = shoot_standoff(b, ctx["size"], ctx.get(end, ctx["size"][0] / 2.0))
    stand = shoot_points(goal, b["goalSide"], standoff, goal_clearance(*ctx["size"]),
                         toward=(sx, sy))[1]
    shoots_forwards = end == "front"
    caps = (speed_cap(b.get("matchSpeed", 127)), speed_cap(b.get("goalSpeed", 127)))
    out = list(seq)
    for leg in (1, 0):              # the goal leg first, so the first leg's places don't move
        pick = next(i for i, s in enumerate(out) if s["kind"] == "pinPickup")
        shot = next(i for i, s in enumerate(out) if s["kind"] == "shootToGoal")
        lo, hi = (0, pick) if leg == 0 else (pick + 1, shot)
        moving = [i for i in range(lo, hi) if out[i]["kind"] in MOTIONS]
        if not moving:
            continue
        first, last = moving[0], moving[-1] + 1
        if last < hi and out[last]["kind"] == "waitUntilDone":
            last += 1
        at = simulate(out[:first], pose)[-1][0] if first else tuple(pose)
        old = out[first:last]
        others = [s for s in old if s["kind"] not in MOTIONS and s["kind"] != "waitUntilDone"]
        old_end = simulate(old, at)[-1][0]
        limit = _harm(old, at, ctx, (goal,)) + 0.05 if ctx.get("avoid") else None
        top = min(caps[leg], max(1.0, min(127.0, float(b["maxSpeed"]))))
        if leg == 0:
            way = None
            for back in (None, 0.0):
                way = way or points_only_way(at, (sx, sy), square, ctx, front, goal, exit_range,
                                             back=back, top=top, limit=limit)
        else:
            want = heading_to(stand[0], stand[1], goal[0], goal[1], shoots_forwards)
            # off the matchload it reverses straight out first, as far as the block's backupIn
            way = points_only_way(at, stand, want, ctx, shoots_forwards, goal, exit_range,
                                  back=max(5.0, float(b["backupIn"]) - 2.0), top=top, limit=limit)
        if way is None or math.dist(simulate(way, at)[-1][0][:2], old_end[:2]) > 4.0:
            continue
        _auto_times(way, at, ctx)
        out[first:last] = way[:-2] + others + way[-2:]
    return out


def shoot_blocks(b, pose, ctx=None):
    """_shoot_moves, with the block's own drive timeout on it."""
    return _own_timeouts(_shoot_moves(b, pose, ctx), b)


def _shoot_moves(b, pose, ctx=None):
    """The ordinary blocks a Shoot at goal block `b` stands for when the robot starts it from
    `pose`: round the other goals (SMOOTH drives through those points, STRAIGHT aims down each
    leg first), out to the point on the chosen side, face the goal, drive in straight, face it
    again to square up (with the robot's claw on the BACK, it is the back that faces the goal and the run
    in is reversed; the way round is still driven forwards), then lift to Level1 and claw ON, which opens it (a pin), or shootToGoal. With liftOnWay the
    lift also sets off first thing, without being waited for (see lift_on_way_problem).
    smoothMotion flows the moves together where the simulator says that costs no aim (see
    _smooth_shot)."""
    ctx = ctx or PLAN_CTX
    size, avoid = ctx["size"], ctx["avoid"]
    exitRange = float(b.get("earlyExitRange", ctx["exit"]))     # the hand-over between the points
    goal = (float(b["x"]), float(b["y"]))
    end = claw_end(ctx)
    forwards = end == "front"           # a claw on the back: turn it to the goal and reverse in
    pre, stand = shoot_points(goal, b["goalSide"],
                              shoot_standoff(b, size, ctx.get(end, size[0] / 2.0)),
                              goal_clearance(*size), toward=(pose[0], pose[1]))
    wps = plan_route((pose[0], pose[1]), pre, size, avoid, ctx.get("pins", ()))
    # goalCurves off (the window sets it): turn and drive straight to a goal. The robot stalls on a
    # moveToPose into one: lemlib's curve speed limit leaves the motors too little power.
    curves = ctx.get("goalCurves", True)
    smooth = curves and b.get("drive", "SMOOTH") == "SMOOTH"
    # ...but smooth motion still rolls through the points, so the path rounds off like a drawn one
    blend = not curves and bool(b.get("blend", b.get("smoothMotion", True)))

    def goalTurn():
        return [new_block("turnToPoint", x=goal[0], y=goal[1], forwards=forwards),
                new_block("waitUntilDone")]

    def moves(flowing, aim_each):
        """The way to the goal. flowing: roll through the points on the way. aim_each: turn to
        face each leg before driving it, so the robot keeps to the planned lines."""
        out = []
        heading, prev = pose[2], (pose[0], pose[1])
        for i, p in enumerate(wps + [pre]):
            want = heading_to(prev[0], prev[1], p[0], p[1])
            flow = blend or (flowing and i < len(wps))     # blend: through the last point too
            if (aim_each or not smooth) and abs((want - heading + 180) % 360 - 180) > 3.0:
                turn = new_block("turnToHeading", theta=round(want, 2))
                if blend:       # hand over to the drive before the turn has stopped
                    turn.update(minSpeed=SMOOTH_TURN[0], earlyExitRange=SMOOTH_TURN[1])
                out += [turn, new_block("waitUntilDone")]
            out += [new_block("moveToPoint", x=round(p[0], 1), y=round(p[1], 1),
                              minSpeed=40 if flow else 0,
                              earlyExitRange=exitRange if flow else 0.0),
                    new_block("waitUntilDone")]
            heading, prev = want, p
        # face the goal BEFORE the last run in, so that run is a straight line along the heading
        if not blend:
            out += goalTurn()
        out += [new_block("moveToPoint", x=round(stand[0], 1), y=round(stand[1], 1),
                          forwards=forwards), new_block("waitUntilDone")]
        return out + goalTurn()

    seq = moves(smooth, False)
    if blend:       # rolling through can swing the robot wide: then it stops at the points instead
        rolled, end = seq, simulate(seq, pose)[-1][0]
        blend = False
        seq = moves(smooth, False)      # the stop-at-each-point way, to compare against
        if math.dist(end[:2], stand) <= BLEND_MAX_OFF_IN and (
                not avoid or _harm(rolled, pose, ctx, (goal,)) <= _harm(seq, pose, ctx, (goal,)) + 0.05):
            seq, blend = rolled, True
    drawn = None
    if not curves and bool(b.get("blend", b.get("smoothMotion", True))) and not (wps and avoid) \
            and not ctx.get("quick"):
        limit = _harm(seq, pose, ctx, (goal,)) + 0.05 if avoid else None   # no nearer anything
        drawn = points_only_way(pose, stand, heading_to(stand[0], stand[1], goal[0], goal[1], forwards),
                                ctx, forwards, goal, float(b.get("earlyExitRange", ctx["exit"])) or 6.0,
                                limit=limit)
        if drawn is not None:
            seq = drawn
    if wps and avoid:       # rolling through the points cuts their corners: only if that's clean
        harm = _harm(seq, pose, ctx, (goal,))
        if harm > 0:
            careful = moves(False, True)
            if _harm(careful, pose, ctx, (goal,)) < harm:
                seq = careful
    level = shoot_level(b)
    if level is not None:               # at the goal: don't go on until the lift is there
        seq.append(new_block("liftToLevel", level=level, position="LIFT", waitLift="YES",
                             timeout=2000))
        if b.get("liftOnWay") == "YES" and not lift_on_way_problem(b):
            seq.insert(0, new_block("liftToLevel", level=level, position="LIFT", waitLift="NO",
                                    timeout=2000))
    if b.get("isPin") == "YES":         # a pin: claw on
        seq.append(new_block("claw", clawWhich="CLAW", clawState="ON"))
    else:
        seq.append(new_block("shootToGoal", timeout=int(b["timeout"])))
    # quick: something is being dragged, so the smoothing, which takes a while, waits for it
    if curves and b.get("smoothMotion", True) and not ctx.get("quick"):
        plain = copy.deepcopy(seq)
        smoothed = _smooth_shot(seq, pose, goal, ctx, forwards)
        if smoothed is not None and _harm(smoothed, pose, ctx, (goal,)) \
                <= _harm(seq, pose, ctx, (goal,)) + 0.05:
            return _curve_to_goal(smoothed, pose, goal, ctx, forwards, leads=SHOT_LEADS,
                                  roll_outs=SHOT_ROLL_OUTS, plain=plain)
    if ctx.get("auto", True):           # each drive / turn gets the timeout that suits it
        p = tuple(pose)
        for sb in seq:
            if sb["kind"] in TIMED_KINDS:
                sb["timeout"] = auto_timeout_ms(sb, p)
            p = simulate([sb], p)[0][0]
    return seq


MAX_CYCLES = 10
ROBOT_MAX_STEPS = 320       # kMaxSteps in src/laptop_plan.cpp: the brain drops steps beyond it


def cycle_count(b):
    """How many times Go to matchload block `b` fetches and scores: 1 .. MAX_CYCLES."""
    try:
        return max(1, min(MAX_CYCLES, int(b.get("cycles", 1))))
    except (TypeError, ValueError, OverflowError):
        return 1


# what each cycle of a Go to matchload can have its own of -> where cycles 2 on are kept
CYCLE_LISTS = {"level": "cycleLevels", "goalSpeed": "cycleGoalSpeeds",
               "matchSpeed": "cycleMatchSpeeds"}


def cycle_value(b, number, name):
    """What cycle `number` (0 = the first) of a Go to matchload uses for `name`. The first is the
    block's own; later ones are in their list, and one never set is the first's."""
    later = b.get(CYCLE_LISTS[name]) or []
    return later[number - 1] if 0 < number <= len(later) else b.get(name, PARAM_SPEC[name][0])


def with_cycle_value(b, number, name, value):
    """{name, its list} for block `b` with cycle `number` set to `value` and every other cycle
    left as it is. Values of cycles beyond the present count are remembered."""
    kept = max(cycle_count(b), len(b.get(CYCLE_LISTS[name]) or []) + 1, number + 1)
    values = [cycle_value(b, n, name) for n in range(kept)]
    values[number] = value
    return {name: values[0], CYCLE_LISTS[name]: values[1:]}


def cycle_level(b, number):
    return cycle_value(b, number, "level")


def with_cycle_level(b, number, level):
    return with_cycle_value(b, number, "level", level)


def speed_cap(value):
    """A speed limit as lemlib takes it: 1 .. 127."""
    try:
        value = float(value)
    except (TypeError, ValueError):
        return 127.0
    return max(1.0, min(127.0, value)) if math.isfinite(value) else 127.0


def matchload_end(b, ctx=None):
    """"front" or "back": the end of the robot that faces the matchload -- the claw's, unless the
    intake feeds it, when the block's own approach says."""
    if b.get("getPinFromIntake"):
        return "front" if b.get("forwards", True) else "back"
    return claw_end(ctx)


def matchload_pose(b, ctx=None):
    """(x, y, heading, (ux, uy)): where the robot stands at the matchload. (x, y) of the block is
    the matchload itself. The robot is square to the wall nearest it, (ux, uy) pointing into that
    wall, with the facing end's edge on the matchload."""
    ctx = ctx or PLAN_CTX
    mx, my = float(b["x"]), float(b["y"])
    ux, uy = (math.copysign(1.0, mx), 0.0) if abs(mx) > abs(my) \
        else (0.0, math.copysign(1.0, my) if my else 1.0)
    end = matchload_end(b, ctx)
    edge = ctx.get(end, ctx["size"][0] / 2.0)
    heading = math.degrees(math.atan2(ux, uy)) + (0.0 if end == "front" else 180.0)
    return mx - ux * edge, my - uy * edge, heading % 360.0, (ux, uy)


def follow_up(blocks, i):
    """What comes after block i that moves the robot: "matchload" if it fetches again (nothing
    raising the lift in between), "move" for anything else that drives or turns, or None."""
    moves = False
    for later in blocks[i + 1:]:
        kind = later["kind"]
        if kind == "goToMatchload":
            return "matchload"
        moves = moves or kind in MOTIONS or kind in ("goToPin", "shootAtGoal")
        if kind in ("shootAtGoal", "liftToLevel", "liftToAngle", "liftCombo", "goToPin"):
            break               # the lift is up to those blocks from here on
    return "move" if moves or any(x["kind"] in MOTIONS or x["kind"] in ("goToPin", "shootAtGoal")
                                  for x in blocks[i + 1:]) else None


# How Go to matchload smooths its moves. Picked by measuring on the simulator: only what saved time
# without arriving any less squarely at the matchload or the goal.
SMOOTH_NO_TURN_DEG = 45.0       # this near the right way already: just drive, steering on the go
SMOOTH_TURN = (20.0, 5.0)       # (minSpeed, early exit deg) for turns that don't set a final aim
SMOOTH_LINE_UP = (40.0, 6.0)    # (minSpeed, early exit in) rolling through the line-up point
SMOOTH_CURVE_MAX_DEG = 60.0     # curve in only if arriving at the line-up this near to square
SMOOTH_LEAD = 0.3               # ...with this much boomerang in the curve
SMOOTH_BACK_OUT = (30.0, 3.0)   # (minSpeed, early exit in) leaving the matchload
# Round the pins nothing is smoothed on trust: each change is tried on the exact route and kept only
# if the simulated robot does no worse by these.
PIN_SMOOTH_ROOM = PIN_TOUCH_IN + 0.75   # no pin may come nearer than this, or than it did before
PIN_SMOOTH_IN, PIN_SMOOTH_DEG = 0.75, 1.5   # how much less exactly it may arrive
PIN_SMOOTH_WALL = 0.2                   # ...and how much further a corner may go past a wall
_pin_smooth_cache = {}                  # trying them means simulating, and the map re-asks a lot


def _pin_gaps(frames, pins, front, back, width):
    """For each of `pins`, how near the robot's outline ever comes to it (99 if never near)."""
    gaps = [99.0] * len(pins)
    reach = math.hypot(max(front, back), width / 2.0) + PIN_SMOOTH_ROOM + 1.0
    for x, y, heading in frames:
        near = [n for n, p in enumerate(pins) if abs(p[0] - x) < reach and abs(p[1] - y) < reach]
        if not near:
            continue
        s, c = math.sin(math.radians(heading)), math.cos(math.radians(heading))
        for n in near:
            dx, dy = pins[n][0] - x, pins[n][1] - y
            along = dx * s + dy * c
            past = max(along - front, -back - along, 0.0)
            gap = math.hypot(past, max(abs(dx * c - dy * s) - width / 2.0, 0.0))
            gaps[n] = min(gaps[n], gap)
    return gaps


def _past_wall(frames, front, back, width):
    """The furthest any corner of the robot gets beyond a wall."""
    worst = 0.0
    for x, y, heading in frames:
        if max(abs(x), abs(y)) + math.hypot(max(front, back), width / 2.0) <= FIELD_IN / 2:
            continue
        s, c = math.sin(math.radians(heading)), math.cos(math.radians(heading))
        for a in (front, -back):
            for side in (-width / 2.0, width / 2.0):
                worst = max(worst, abs(x + s * a + c * side) - FIELD_IN / 2,
                            abs(y + c * a - s * side) - FIELD_IN / 2)
    return worst


def _judge(seq, pose, pins, front, back, width):
    """What a try is judged on: (pose at the pickup, pose at the end, pin gaps, past the walls,
    seconds)."""
    poses = []
    try:
        sim = simulate(seq, tuple(pose), poses=poses)
    finally:
        Robot.recorder = None
    frames = [p for seen in poses for p in seen]
    pick = next(i for i, s in enumerate(seq) if s["kind"] == "pinPickup")
    return (sim[pick][0], sim[-1][0], _pin_gaps(frames, pins, front, back, width),
            _past_wall(frames, front, back, width), estimate_seconds(seq, pose)[0],
            body_hits(frames, front, back, width)[1])


def _smooth_round_pins(seq, pose, pins, ctx, square, low, top, held=()):
    """`seq`, the exact stop-and-turn Go to matchload, made to flow wherever the simulator says
    that costs nothing: see the PIN_SMOOTH_ limits."""
    width = ctx["size"][1]
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    key = json.dumps([seq, [round(v, 2) for v in pose], pins, front, back, width, square, low,
                      top, sorted(held), drive_scale()])
    if key in _pin_smooth_cache:
        return copy.deepcopy(_pin_smooth_cache[key])

    long_enough = [dict(s, timeout=8000) if s["kind"] in TIMED_KINDS else dict(s) for s in seq]
    judge = lambda s: _judge(s, pose, pins, front, back, width)
    exact = judge(long_enough)

    def as_good(got):
        for at in (0, 1):       # at the pickup, and at the end
            (x, y, th), (ex, ey, eth) = got[at], exact[at]
            if math.hypot(x - ex, y - ey) > PIN_SMOOTH_IN or abs(angle_err(eth, th)) > PIN_SMOOTH_DEG:
                return False
        return all(g >= min(was, PIN_SMOOTH_ROOM) - 0.05 for g, was in zip(got[2], exact[2])) \
            and got[3] <= exact[3] + PIN_SMOOTH_WALL \
            and all(depth <= max(HIT_IN, exact[5].get(g, 0.0) + 0.1) for g, depth in got[5].items())

    best, took = long_enough, exact[4]

    def attempt(trial):
        nonlocal best, took
        trial = [_within_speeds(s) for s in trial]
        got = judge(trial)
        if got[4] < took - 0.01 and as_good(got):
            best, took = trial, got[4]
            return True
        return False

    turning = ("turnToPoint", "turnToHeading")

    def final_turn(s):          # the aim for the shot: never hurried
        turns = [b for b in best if b["kind"] == "turnToPoint"]
        return bool(turns) and s is turns[-1]

    def curve_in():
        """Line-up drive, square up, drive in -> flow through the line-up and curve in."""
        i = next((i for i, s in enumerate(best) if s["kind"] == "turnToHeading"
                  and abs(angle_err(s["theta"], square)) < 0.1), None)
        if i is None or i < 2 or best[i - 2]["kind"] != "moveToPoint" \
                or best[i + 2]["kind"] != "moveToPoint":
            return
        into = best[i + 2]
        line = dict(best[i - 2], minSpeed=max(low, min(SMOOTH_LINE_UP[0], top)),
                    earlyExitRange=SMOOTH_LINE_UP[1])
        cap = min(top, into["maxSpeed"], best[i - 2]["maxSpeed"])
        curve = new_block("moveToPose", x=into["x"], y=into["y"], theta=round(square, 2),
                          forwards=into["forwards"], lead=SMOOTH_LEAD, maxSpeed=cap,
                          minSpeed=min(low, cap), timeout=8000)
        attempt(best[:i - 2] + [line, best[i - 1], curve] + best[i + 3:])

    if ctx.get("goalCurves", True):
        curve_in()
    i = 0
    while i < len(best):
        s = best[i]
        if s["kind"] in turning and not final_turn(s):
            # leave the turn out and let the drive steer; failing that, hand over early
            squaring = s["kind"] == "turnToHeading" and abs(angle_err(s["theta"], square)) < 0.1
            dropped = not squaring and attempt(best[:i] + best[i + 2:])
            if dropped:
                continue
            attempt(best[:i] + [dict(s, minSpeed=min(SMOOTH_TURN[0], top),
                                     earlyExitRange=SMOOTH_TURN[1])] + best[i + 1:])
        elif s["kind"] == "moveToPoint" and s["earlyExitRange"] == 0 \
                and (s["x"], s["y"]) not in held:      # backing out runs to its end
            for speed, early in (SMOOTH_LINE_UP, SMOOTH_BACK_OUT, (30.0, 2.0)):
                flowing = dict(s, minSpeed=max(low, min(speed, top)), earlyExitRange=early)
                trial = best[:i] + [flowing] + best[i + 1:]
                # rolling on: the turn that follows may not be needed, the next drive steers
                after = i + 2
                if after < len(trial) and trial[after]["kind"] in turning \
                        and not final_turn(trial[after]) \
                        and attempt(trial[:after] + trial[after + 2:]):
                    break
                if attempt(trial):
                    break
        i += 1

    out = copy.deepcopy(best)
    originals = [dict(s) for s in out]
    if ctx.get("auto", True):
        p = tuple(pose)
        for s in out:
            if s["kind"] in TIMED_KINDS:
                s["timeout"] = auto_timeout_ms(s, p)
            p = simulate([s], p)[0][0]
    else:                       # timeouts as they were
        for s in out:
            if s["kind"] in TIMED_KINDS and s["timeout"] == 8000:
                s["timeout"] = new_block(s["kind"])["timeout"]
    if originals and not as_good(judge(out)):      # a real timeout cut something short
        out = copy.deepcopy(seq)
    if len(_pin_smooth_cache) > 200:
        _pin_smooth_cache.clear()
    _pin_smooth_cache[key] = copy.deepcopy(out)
    return out


def _to_goal_span(seq):
    """(first, end) of the moves from the matchload pickup to the shot."""
    first = next(i for i, s in enumerate(seq) if s["kind"] == "pinPickup") + 1
    end = next(i for i, s in enumerate(seq) if s["kind"] == "shootToGoal")
    return first, end


def _within_speeds(s):
    """`s` with its minSpeed no higher than its maxSpeed: lemlib would otherwise drive at the
    minimum, over the limit asked for."""
    if "minSpeed" in s and s["minSpeed"] > s["maxSpeed"]:
        return dict(s, minSpeed=s["maxSpeed"])
    return s


def goal_trip_seconds(b, pose, ctx=None, then=None):
    """About how long Go to matchload `b` takes from leaving the matchload to standing at the
    goal: with lift async, the time the lift has to get up before the robot waits for it."""
    seq = matchload_blocks(b, pose, ctx, then)
    first, end = _to_goal_span(seq)
    times = []
    simulate(seq, tuple(pose), times=times)
    return sum(step_seconds(s, ms)[0] for s, ms in zip(seq[first:end], times[first:end])
               if s["kind"] in TIMED_KINDS)


_matchload_cache = {}


def matchload_blocks(b, pose, ctx=None, then=None):
    """The blocks Go to matchload `b` stands for (see _plan_matchload). Planning it means many
    simulated runs, and the window asks for the same one several times over (the preview, the
    trip time, the pin warnings, the estimate), so answers are kept."""
    ctx = ctx or PLAN_CTX
    # everything the answer depends on
    key = repr((sorted(without_view(b).items()), tuple(pose), sorted(ctx.items()), then, PINS,
                GOALS, LIFT_LEVELS, COMBO_LEVELS, DROP_LEVELS, LEVEL_ANGLES, drive_scale()))
    if key not in _matchload_cache:
        if len(_matchload_cache) > 100:
            _matchload_cache.clear()
        _matchload_cache[key] = _plan_cycles(b, pose, ctx, then)
    return copy.deepcopy(_matchload_cache[key])


def _plan_cycles(b, pose, ctx, then):
    """Go to matchload `b`, cycle_count() times over. Each cycle is planned from where the one
    before leaves the robot. All but the last end as a block followed by another Go to matchload
    does: backed off the goal and the lift lowered, ready for the next pin."""
    total = cycle_count(b)
    if total == 1:
        return _plan_matchload(b, pose, ctx, then)
    seq, at = [], tuple(pose)
    for number in range(total):
        one = {k: v for k, v in b.items() if k not in CYCLE_LISTS.values()}
        one.update({name: cycle_value(b, number, name) for name in CYCLE_LISTS}, cycles=1)
        last = number == total - 1
        part = matchload_blocks(one, at, ctx, then if last else "matchload")
        if number and b.get("homeAsync"):       # the lift must be down before it goes in
            part = _await_lift(part)
        if not last:        # backing off the goal is the start of the next way to the matchload
            part = _slow_back_off(part, at, ctx, speed_cap(cycle_value(b, number + 1,
                                                                       "matchSpeed")))
        at = simulate(part, at)[-1][0]
        if number and claw_left_open(seq) and opens_the_claw(part[0]):
            part = part[1:]             # the shot before already opened it, ready for this pin
        seq += part
    return seq


def _await_lift(part):
    """`part` with a wait for the homing lift put in before the last move into the matchload."""
    pick = next(i for i, s in enumerate(part) if s["kind"] == "pinPickup")
    into = max(i for i in range(pick) if part[i]["kind"] in ("moveToPoint", "moveToPose"))
    return part[:into] + [new_block("liftWait", timeout=5000)] + part[into:]


def _slow_back_off(part, pose, ctx, cap):
    """`part` with the drive off the goal, after the shot, held to `cap` (and timed to suit)."""
    if cap >= 127:
        return part
    shot = next(i for i, s in enumerate(part) if s["kind"] == "shootToGoal")
    out = list(part)
    for i in range(shot + 1, len(out)):
        if "maxSpeed" in out[i]:
            out[i] = _within_speeds(dict(out[i], maxSpeed=min(out[i]["maxSpeed"], cap)))
            if (ctx or PLAN_CTX).get("auto", True) and out[i]["kind"] in TIMED_KINDS:
                out[i]["timeout"] = auto_timeout_ms(out[i], simulate(out[:i], pose)[-1][0])
    return out


def _plan_matchload(b, pose, ctx, then):
    seq = _plan_matchload_moves(b, pose, ctx, then)
    if not ctx.get("goalCurves", True):
        seq = _matchload_points_only(seq, b, pose, ctx, (float(b["goalX"]), float(b["goalY"])))
    return _own_timeouts(seq, b)


def _plan_matchload_moves(b, pose, ctx, then):
    """The blocks Go to matchload `b` stands for (see _matchload_moves). The flowing version is
    used where its body stays off the walls and the other goals; where it doesn't, the robot
    keeps to the planned lines instead, stopping to turn, if that is cleaner."""
    goal = (float(b["goalX"]), float(b["goalY"]))
    seq = _matchload_moves(b, pose, ctx, then, careful=False)
    if not ctx["avoid"]:
        return _matchload_curve(seq, b, pose, ctx, goal)
    harm = _harm(seq, pose, ctx, (goal,))
    if harm > 0:
        other = _matchload_moves(b, pose, ctx, then, careful=True)
        if _harm(other, pose, ctx, (goal,)) < harm - 0.05:
            seq = other
    return _matchload_curve(seq, b, pose, ctx, goal)


TURN_CLEAR_IN = 1.0     # spare between the turning robot and a wall once it has backed out
STOP_SHORT_IN = 1.0     # a drive can end about this short of its point
SIDE_CLEAR_IN = 1.5     # spare wanted to a wall beside it: with less, it eases away from that wall
# ...by reversing on in a gentle curve: this long for each inch it has to move sideways, within
# these limits. Too short can't get across near a corner; too long bends the way to the goal.
SIDE_ARC_PER_IN, SIDE_ARC_MIN_IN, SIDE_ARC_MAX_IN = 12.0, 10.0, 16.0     # (lemlib stops
# steering within 7.5 in of a move's point, so a shorter second part would only go straight)
SIDE_STEER_IN = 0.7         # only a wall with less spare than this to the spin is steered away from;
SIDE_EXTRA_BACK_IN = 4.0    # with more (but under SIDE_CLEAR_IN) one straight reverse goes further
SIDE_ROLL = (30.0, 2.0)     # (minSpeed, early exit in) rolling from the straight part into the curve


def turn_radius(ctx):
    """How far the furthest corner is from the point the robot turns about, from its measured
    edges (the tracking point is rarely the middle)."""
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    return math.hypot(max(front, back), ctx["size"][1] / 2.0)


def back_out_points(stand, into, ctx, at_least=0.0, early=0.0):
    """The point(s) the robot backs to from `stand`, where it is square to the wall in direction
    `into` (a unit vector), before anything may turn it: far enough from that wall for any corner
    to swing round, and at least `at_least`. When a wall beside it is also too near to turn by,
    a second point reverses on, easing away from that one. `early`: how far short a drive may
    hand over. [] if it has room already and wasn't asked to move."""
    (sx, sy), (ux, uy) = stand, into
    vx, vy = -uy, ux                                    # along the wall it faces
    need = turn_radius(ctx) + TURN_CLEAR_IN
    ahead, across = sx * ux + sy * uy, sx * vx + sy * vy
    short = need - (FIELD_IN / 2 - ahead)               # still to back off the wall it faces
    back = max(at_least, short + max(early, STOP_SHORT_IN) if short > 0 else 0.0)
    room = FIELD_IN / 2 - turn_radius(ctx) - SIDE_CLEAR_IN     # how near a side wall it may turn
    spare = FIELD_IN / 2 - abs(across) - turn_radius(ctx)
    eased = max(-room, min(room, across)) if spare < SIDE_STEER_IN else across
    if SIDE_STEER_IN <= spare < SIDE_CLEAR_IN and back > 0:     # close, not in the way:
        back += SIDE_EXTRA_BACK_IN                              # the same one reverse, longer
    if back <= 0 and eased == across:
        return []
    at = lambda a, c: (round(ux * a + vx * c, 1), round(uy * a + vy * c, 1))
    steers = abs(eased - across) > 0.05
    if steers and back > 0:             # the first part hands over a little early, rolling
        back += SIDE_ROLL[1]
    points = [at(ahead - back, across)] if back > 0 else []
    if steers:                          # only once clear of the first wall: curving turns it
        arc = max(SIDE_ARC_MIN_IN, min(SIDE_ARC_MAX_IN, SIDE_ARC_PER_IN * abs(eased - across)))
        points.append(at(ahead - back - arc,
                         eased - math.copysign(STOP_SHORT_IN, across)))
    return points


def _matchload_curve(seq, b, pose, ctx, goal):
    """With smoothMotion, the way in to the goal after the pickup as one curve (_curve_to_goal).
    The intake's trip only reverses, so it is the robot's back that arrives."""
    if not b.get("smoothMotion", True) or not ctx.get("goalCurves", True):
        return seq
    first, end = _to_goal_span(seq)
    held = _held_points(b, ctx)
    for i in range(first, end):         # after the last of the backing out
        if seq[i]["kind"] == "moveToPoint" and (seq[i]["x"], seq[i]["y"]) in held:
            first = i + 1
    into = [s for s in seq[first:end] if s["kind"] in ("moveToPoint", "moveToPose")]
    if not into:
        return seq
    pins = matchload_pins(b) if b.get("avoidPins") else ()
    return _curve_to_goal(seq, pose, goal, ctx, bool(into[-1]["forwards"]), first, pins)


def side_spare(b, ctx):
    """How much more room than it needs to spin the robot has to the wall beside it as it stands
    at Go to matchload `b`'s matchload (negative: not enough)."""
    sx, sy, _square, (ux, uy) = matchload_pose(b, ctx)
    return FIELD_IN / 2 - abs(sx * -uy + sy * ux) - turn_radius(ctx)


def _roll_back_out(seq, outward, smooth, low, top):
    """Speeds for the backing-out moves just added to the end of `seq`. Two of them roll into
    each other, so the robot backs in one motion. A single one hands over early only when
    `smooth` says it may."""
    if len(outward) == 2:
        seq[-4].update(minSpeed=max(low, min(SIDE_ROLL[0], top)), earlyExitRange=SIDE_ROLL[1])
    elif len(outward) == 1 and smooth:
        seq[-2].update(minSpeed=max(low, min(SMOOTH_BACK_OUT[0], top)),
                       earlyExitRange=SMOOTH_BACK_OUT[1])


def _backs_out(b, ctx):
    """The points Go to matchload `b` backs to after the pickup, before it may turn."""
    intake = bool(b["getPinFromIntake"])
    approach = matchload_end(b, ctx) == "front"
    if intake and not approach:     # (it only reverses, and it came in backwards: see warnings)
        return []
    sx, sy, _square, into = matchload_pose(b, ctx)
    smooth = bool(b.get("smoothMotion", True))
    return back_out_points((sx, sy), into, ctx,
                           at_least=0.0 if intake else max(0.0, float(b["backupIn"])),
                           early=SMOOTH_BACK_OUT[1] if smooth else 0.0)


def _held_points(b, ctx):
    return set(_backs_out(b, ctx))


def _matchload_moves(b, pose, ctx=None, then=None, careful=False):
    """The ordinary blocks a Go to matchload block stands for, started from `pose`.
    Open the claw, and go to a line-up point `lineUpIn`
    short of where it stands at the matchload (see matchload_pose). There it turns square to the
    wall and drives straight in, and pinPickup takes the pin and raises the lift. With the
    pin sensor it closes when it sees the pin, and only stops the run for a missing one when
    stopIfNoPin is on; a robot without the sensor just closes the claw there.
    Sensor: the claw end goes in first; afterwards back straight out `backupIn`, go round to the
    goal's side, turn the claw end to the goal and go in.
    Intake: the approach is forwards or backwards as the block says; afterwards the robot only
    reverses to the goal, with no turn of its own, so its back arrives there.
    waitLift NO starts the scoring level as the robot leaves the matchload and waits for it at the
    goal; YES raises it at the goal. Either way it then drops with shootToGoal.
    avoidPins routes the free legs round the field's pins too, and stops to turn at each point on
    the way so the robot keeps to that route (except reversing with the intake, which never
    turns). It is no promise: see pin_touches.
    `then` is follow_up(): when the plan moves again afterwards, the robot first backs straight
    off the goal it is pressed against (`backOffIn`) so it has room to turn; when it goes to the
    matchload again it also lowers the lift, which the pickup needs down.
    smoothMotion skips a small first turn, curves into the matchload to arrive square without
    stopping at the line-up point, flows out of backing away, and lets turns that don't set a
    final aim hand over early. The last turn at the goal is never hurried. With avoidPins the
    same kinds of change are made one at a time to the exact route, and only those the simulator
    shows cost no room round a pin or accuracy are kept (_smooth_round_pins).
    minSpeed / maxSpeed apply to the drives, not the turns. goalSpeed is a second limit on
    everything from the pickup to the shot, turns too, so the trip can be slowed to suit the lift
    without slowing the way to the matchload."""
    ctx = ctx or PLAN_CTX
    size, avoid = ctx["size"], ctx["avoid"]
    intake = bool(b["getPinFromIntake"])
    approach = matchload_end(b, ctx) == "front"     # True: it drives in forwards
    top = max(1.0, min(127.0, float(b["maxSpeed"])))
    low = max(0.0, min(top, float(b["minSpeed"])))
    goal = (float(b["goalX"]), float(b["goalY"]))
    sx, sy, square, (ux, uy) = matchload_pose(b, ctx)
    spot = (sx, sy)
    clamp = lambda v: max(-FIELD_LIMIT, min(FIELD_LIMIT, v))
    run_in = max(0.0, float(b["lineUpIn"]))
    line_up = (clamp(sx - ux * run_in), clamp(sy - uy * run_in))
    asyncLift = b["waitLift"] == "NO"

    def drive(p, forwards, flow=False):     # flow: hand over to the next leg without stopping
        return [new_block("moveToPoint", x=round(p[0], 1), y=round(p[1], 1), forwards=forwards,
                          maxSpeed=top, minSpeed=max(low, min(40.0, top)) if flow else low,
                          earlyExitRange=float(ctx["exit"]) if flow else 0.0),
                new_block("waitUntilDone")]

    def pose_after(blocks):
        return simulate(blocks, tuple(pose))[-1][0] if blocks else tuple(pose)

    pins = matchload_pins(b) if b.get("avoidPins") else []
    exact = bool(pins) or careful       # keep to the planned lines: stop and turn at each point
    wps = plan_route((pose[0], pose[1]), line_up, size, avoid, pins)
    sensor = not intake and bool(ctx.get("pinSensor", True))
    seq = [new_block("claw", clawWhich="CLAW", clawState="ON")]     # ON = open
    smooth = bool(b.get("smoothMotion", True)) and not exact
    first = (wps + [line_up])[0]
    if math.hypot(first[0] - pose[0], first[1] - pose[1]) > 1.0:
        off = abs(angle_err(heading_to(pose[0], pose[1], first[0], first[1], approach), pose[2]))
        if not (smooth and off <= SMOOTH_NO_TURN_DEG):
            seq += [new_block("turnToPoint", x=round(first[0], 1), y=round(first[1], 1),
                              forwards=approach), new_block("waitUntilDone")]
        if exact:       # turn, then drive, at every point: a curve would cut the corner
            for n, p in enumerate(wps + [line_up]):
                if n:
                    seq += [new_block("turnToPoint", x=round(p[0], 1), y=round(p[1], 1),
                                      forwards=approach), new_block("waitUntilDone")]
                seq += drive(p, approach)
        else:
            for p in wps:
                seq += drive(p, approach, flow=True)
            seq += drive(line_up, approach)
    # curve in: possible when there is a drive to the line-up and it arrives heading nearly square
    curve = False
    if smooth and run_in > 0 and len(seq) > 1 and seq[-2]["kind"] == "moveToPoint" \
            and (seq[-2]["x"], seq[-2]["y"]) == (round(line_up[0], 1), round(line_up[1], 1)):
        frm = pose_after(seq[:-2])
        leg = heading_to(frm[0], frm[1], line_up[0], line_up[1], approach)
        curve = abs(angle_err(square, leg)) <= SMOOTH_CURVE_MAX_DEG
    rolled = None
    if curve and not ctx.get("goalCurves", True):
        # moveToPoints only: roll through the line-up point and drive on in, if that still arrives
        # on the spot and square to the wall
        trial = copy.deepcopy(seq)
        trial[-2].update(minSpeed=max(low, min(SMOOTH_LINE_UP[0], top)),
                         earlyExitRange=SMOOTH_LINE_UP[1])
        trial += drive(spot, approach)
        end = pose_after(trial)
        if math.dist(end[:2], spot) <= BLEND_MAX_OFF_IN and abs(angle_err(square, end[2])) <= POINT_AIM_DEG:
            rolled = trial
        curve = False
    if rolled is not None:
        seq = rolled
    elif curve:
        seq[-2].update(minSpeed=max(low, min(SMOOTH_LINE_UP[0], top)),
                       earlyExitRange=SMOOTH_LINE_UP[1])
        seq += [new_block("moveToPose", x=round(sx, 1), y=round(sy, 1), theta=round(square, 2),
                          forwards=approach, lead=SMOOTH_LEAD, maxSpeed=top, minSpeed=low),
                new_block("waitUntilDone")]
    else:
        seq += [new_block("turnToHeading", theta=round(square, 2)), new_block("waitUntilDone")]
        seq += drive(spot, approach)
    after_pickup = len(seq) + 1
    # Fast: drive off while the lift is still rising. But a level started async takes the lift over
    # at once, so one lower than the raise would never get the pin clear: that one waits.
    leave = bool(b.get("smoothMotion", True)) and not (asyncLift and LEVEL_ANGLES.get(b["level"], 0.0)
                            < PICKUP_RAISE_DEG + PICKUP_FROM_MAX_DEG)
    seq.append(new_block("pinPickup", getPinFromIntake=intake, useSensor=sensor,
                         waitRaise=not leave,
                         stopIfNoPin=sensor and bool(b.get("stopIfNoPin")),
                         ms=int(b["intakeWaitMs"] if intake else b["confirmMs"] if sensor else 0)))
    lift = dict(level=b["level"], position="LIFT", timeout=int(b["timeout"]))
    if asyncLift:
        seq.append(new_block("liftToLevel", waitLift="NO", **lift))
    if intake:
        standoff = shoot_standoff(b, size, ctx.get("back", size[0] / 2.0))
        pre, stand = shoot_points(goal, b["goalSide"], standoff, goal_clearance(*size),
                                  toward=spot)
        outward = _backs_out(b, ctx)
        for p in outward:
            seq += drive(p, False)
        _roll_back_out(seq, outward, False, low, top)
        left = outward[-1] if outward else spot
        for p in plan_route(left, pre, size, avoid, pins):
            seq += drive(p, False, flow=not exact)
        seq += drive(pre, False) + drive(stand, False)
    else:
        outward = _backs_out(b, ctx)    # straight back first, far enough to turn clear
        for p in outward:
            seq += drive(p, not approach)
        # with a wall close beside it, the reverse finishes before anything starts to turn
        _roll_back_out(seq, outward, smooth and side_spare(b, ctx) >= SIDE_CLEAR_IN, low, top)
        # the way to the goal is Shoot at goal's; its lift and drop are replaced below
        shot = new_block("shootAtGoal", x=goal[0], y=goal[1], goalSide=b["goalSide"],
                         push=b["push"], shootLevel=b["level"], smoothMotion=False, blend=smooth,
                         drive="STRAIGHT" if exact else "SMOOTH")
        to_goal = shoot_blocks(shot, pose_after(seq), dict(ctx, auto=False, pins=pins))[:-2]
        for sub in to_goal:
            if sub["kind"] == "moveToPoint":
                sub["maxSpeed"] = top
                sub["minSpeed"] = max(low, min(sub["minSpeed"], top))
        seq += to_goal
    if smooth:          # hurry every turn but the last at the goal, which is the aim for the shot
        turns = [s for s in seq if s["kind"] == "turnToPoint"]
        final = turns[-1] if not intake and turns and any(
            s is turns[-1] for s in seq[after_pickup:]) else None
        for s in turns:
            if s is not final:
                s.update(minSpeed=min(SMOOTH_TURN[0], top), earlyExitRange=SMOOTH_TURN[1])
    if asyncLift:       # generous: the lift's own time limit, then its arrival combo
        seq.append(new_block("liftWait", timeout=int(b["timeout"]) + 3000))
    else:
        seq.append(new_block("liftToLevel", waitLift="YES", **lift))
    seq.append(new_block("shootToGoal", timeout=int(b["timeout"])))
    if then:
        away = float(b.get("backOffIn", 8.0))
        if away > 0:    # out the way it came in, before anything turns it
            went_in = False if intake else claw_end(ctx) == "front"
            at = pose_after(seq)
            ox, oy = SIDE_DIR[b["goalSide"]]
            seq += drive((clamp(at[0] + ox * away), clamp(at[1] + oy * away)), not went_in)
        if then == "matchload":                     # down again, ready to take the next pin
            seq.append(new_block("homeLift", waitLift="NO" if b.get("homeAsync") else "YES"))
    first, end = _to_goal_span(seq)
    for span, cap in ((range(first - 1), speed_cap(b.get("matchSpeed", 127))),    # to the loader
                      (range(first, end), speed_cap(b.get("goalSpeed", 127)))):   # to the goal
        if cap < 127:
            for i in span:
                if "maxSpeed" in seq[i]:
                    seq[i] = _within_speeds(dict(seq[i], maxSpeed=min(seq[i]["maxSpeed"], cap)))
    if exact and b.get("smoothMotion", True):
        return _smooth_round_pins(seq, pose, pins, ctx, square, low, top, _held_points(b, ctx))
    if ctx.get("auto", True):
        p = tuple(pose)
        for sub in seq:
            if sub["kind"] in TIMED_KINDS:
                sub["timeout"] = auto_timeout_ms(sub, p)
            p = simulate([sub], p)[0][0]
    return seq


def claw_left_open(blocks):
    """True if the claw is sure to be open after `blocks` (plan blocks or robot steps): turned
    on, or let go by a shot at a level that has a drop position. False when not sure."""
    is_open, level = False, None
    drops = lambda at: DROP_LEVELS is not None and at in DROP_LEVELS
    for b in blocks:
        k = b["kind"]
        if k == "claw":
            if b.get("clawWhich", "CLAW") == "CLAW":
                is_open = b.get("clawState") == "ON"
        elif k == "liftToLevel":
            level = b["level"]
            if b.get("position") == "DROP":
                is_open = False
        elif k == "liftToAngle":
            level = None                # not at a level: nothing to drop from
        elif k == "shootToGoal":
            is_open = drops(level)
        elif k == "shootAtGoal":
            level = shoot_level(b) or level
            is_open = b.get("isPin") == "YES" or drops(level)
        elif k == "goToMatchload":
            level = cycle_level(b, cycle_count(b) - 1)
            is_open = drops(level)
        elif k in ("pinPickup", "goToPin", "autoGrabPin", "liftCombo"):
            is_open = False
    return is_open


def opens_the_claw(step):
    return step["kind"] == "claw" and step.get("clawWhich") == "CLAW" \
        and step.get("clawState") == "ON"


def expand_block(b, pose, then=None, claw_open=False):
    """The robot steps Shoot at goal or Go to matchload `b` stands for. `claw_open`: the claw
    is already open when it starts, so a matchload doesn't open it again."""
    if b["kind"] == "goToMatchload":
        steps = matchload_blocks(b, pose, then=then)
        return steps[1:] if claw_open and opens_the_claw(steps[0]) else steps
    return shoot_blocks(b, pose)


# Rough seconds the robot spends on the blocks that are not driven or turned (the simulator times
# those): lift travel, the claws, a drop, homing. Real values depend on the robot; adjust to taste.
EXTRA_S = {"claw": 0.15, "shootToGoal": 0.8, "homeLift": 0.9, "homeClawArm": 1.0, "goToPin": 1.1, "odomReset": 0.3}
MOTION_OVERHEAD_S = 0.05        # per driven / turned block: the hand-over to the next one
AUTO_PERIOD_S = 30.0            # the length of a VEX U autonomous period


CALIBRATION_FILE = os.path.join(HERE, "time_calibration.json")


def _load_calibration():
    try:
        with open(CALIBRATION_FILE, encoding="utf-8") as f:
            d = json.load(f)
        return {"runs": [float(v) for v in d.get("runs", [])][-10:],
                "extra_samples": {k: [float(v) for v in vs][-10:]
                                  for k, vs in d.get("extra_samples", {}).items()}}
    except (OSError, ValueError, AttributeError, TypeError):
        return {"runs": [], "extra_samples": {}}


CAL = _load_calibration()


def _median(vs):
    vs = sorted(vs)
    n = len(vs)
    return vs[n // 2] if n % 2 else (vs[n // 2 - 1] + vs[n // 2]) / 2.0


def drive_scale():
    """How much longer (or shorter) the real robot takes to drive and turn than the simulator,
    learned from the whole-plan runs timed on it. 1.0 until it has run something."""
    return max(0.5, min(2.0, _median(CAL["runs"]))) if CAL["runs"] else 1.0


def extra_seconds(kind):
    """What a lift / claw / drop step really takes, if it has been timed; else the default."""
    samples = CAL["extra_samples"].get(kind)
    return _median(samples) if samples else EXTRA_S.get(kind, 0.0)


def update_calibration(flat, start, step_times):
    """Learn from one completed whole-plan run: `step_times` is robot step -> seconds. A motion
    is async on the robot, so its time lands on the waitUntilDone steps right after it; only
    those motions are compared with the simulator. Returns how many motions it learned from."""
    times = []
    simulate(flat, tuple(start), times=times)
    ratios = []
    n = len(flat)
    for j, b in enumerate(flat):
        sim_s = times[j] / 1000.0 if j < len(times) else 0.0
        if b["kind"] in MOTIONS and sim_s >= 0.3 and j + 1 < n \
                and flat[j + 1]["kind"] == "waitUntilDone":
            real, k = step_times.get(j, 0.0), j + 1
            while k < n and flat[k]["kind"] == "waitUntilDone":
                real += step_times.get(k, 0.0)
                k += 1
            if real > 0:
                ratio = real / (sim_s + MOTION_OVERHEAD_S)
                if 0.3 <= ratio <= 3.0:
                    ratios.append(ratio)
        elif b["kind"] in ("claw", "shootToGoal", "homeLift") and b.get("waitLift") != "NO":
            t = step_times.get(j, 0.0)
            if 0.02 < t < 6.0:
                CAL["extra_samples"].setdefault(b["kind"], []).append(round(t, 3))
                del CAL["extra_samples"][b["kind"]][:-10]
    if ratios:
        CAL["runs"].append(round(_median(ratios), 4))
        del CAL["runs"][:-10]
    try:
        with open(CALIBRATION_FILE, "w", encoding="utf-8") as f:
            json.dump(CAL, f, indent=1)
    except OSError:
        pass
    return len(ratios)


def step_drift(flat, start, step_poses):
    """flat index of a motion -> inches between where the robot really was when it finished
    (the end of the waitUntilDone steps after it) and where the simulator says it ends."""
    sim = simulate(flat, tuple(start))
    out = {}
    n = len(flat)
    for j, b in enumerate(flat):
        if b["kind"] in MOTIONS and j < len(sim):
            k = j
            while k + 1 < n and flat[k + 1]["kind"] == "waitUntilDone":
                k += 1
            pose = step_poses.get(k)
            if pose and k > j:
                ex, ey = sim[j][0][0], sim[j][0][1]
                out[j] = math.hypot(pose[0] - ex, pose[1] - ey)
    return out


def estimate_seconds(flat, start):
    """(total, driving, other) seconds the plan should take: the simulator's time for every drive
    and turn, plus a fixed allowance for lifts, claws, drops and waits. An estimate: the real
    robot is a little slower than the simulator on long moves and faster on short ones."""
    times = []
    simulate(flat, tuple(start), times=times)
    driving = other = 0.0
    for b, ms in zip(flat, times):
        moving, still = step_seconds(b, ms)
        driving += moving
        other += still
    return driving + other, driving, other


def step_seconds(b, ms):
    """(seconds moving, seconds standing) for one block the simulator gives `ms` of motion."""
    k = b["kind"]
    if k in TIMED_KINDS:
        return (ms / 1000.0 * drive_scale() + MOTION_OVERHEAD_S,
                EXTRA_S["goToPin"] if k == "goToPin" else 0.0)
    if k == "wait":
        return 0.0, b["ms"] / 1000.0
    if k == "pinPickup":        # the intake always takes its whole wait; the sensor stops early
        wait = b["ms"] / 1000.0 if b["getPinFromIntake"] else 0.2 if b["useSensor"] else 0.0
        return 0.0, wait + (0.8 if b.get("waitRaise", True) else 0.15)   # 0.15: the claw shutting
    if k == "liftWait":
        return 0.0, 0.3
    if k in ("stallReset", "driveStraight", "holdTurn"):    # the drive (stall reset: and the settle on the wall)
        return ms / 1000.0, 0.0
    if k == "homeLift" and b.get("waitLift") == "NO":
        return 0.0, 0.0
    if k == "clawArmToAngle":
        return 0.0, 0.5 if b.get("waitLift") == "YES" else 0.0
    if k in ("liftToLevel", "liftToAngle"):
        return 0.0, 0.8 if b.get("waitLift") == "YES" else 0.0
    return 0.0, extra_seconds(k)


def timeline(flat, start):
    """The run as it should play out: [(seconds, x, y, heading, index into flat), ...] from the
    simulator's pose every loop. Timed like estimate_seconds, so motions are stretched by what the
    robot's own runs have taught it, and the robot stands still for lifts, claws and waits. Blocks
    play one after another: anything meant to happen during a motion is shown after it."""
    start = tuple(float(v) for v in start)
    times, poses = [], []
    try:        # in one go, as the map does: the robot carries its speed from block to block
        sim = simulate(flat, start, times=times, poses=poses)
    finally:
        Robot.recorder = None
    t = 0.0
    frames = [(t,) + start + (0,)]
    for i, (b, ms, seen, (pose, _shape)) in enumerate(zip(flat, times, poses, sim)):
        moving, still = step_seconds(b, ms)
        for n, p in enumerate(seen, 1):
            frames.append((t + moving * n / len(seen),) + p + (i,))
        t += moving
        frames.append((t,) + tuple(pose) + (i,))
        if still:
            t += still
            frames.append((t,) + tuple(pose) + (i,))
    return frames


def frame_at(frames, seconds):
    """The frame showing at `seconds` into a timeline()."""
    at = bisect.bisect_right(frames, seconds, key=lambda f: f[0])
    return frames[max(0, min(len(frames) - 1, at - 1))]


# The drives a Go to matchload / Shoot at goal stands for run as moveToPointStrict on the robot: each keeps
# going until it is at its point, and backs off and goes round when something stops it. The last drive
# before the pickup or the shot presses into the matchload / goal on purpose, so a stall within
# CONTACT_IN (or the shot's push + 1.5 in) of its point counts as there.
CONTACT_IN = 3.0
_CONTACT_SKIP = ("waitUntilDone", "turnToPoint", "turnToHeading", "liftWait", "liftToLevel", "liftToAngle", "claw",
                 "clawArmToAngle")


def strict_drives(sub, b):
    """Marks every moveToPoint of an expanded Go to matchload / Shoot at goal `sub` strict (in place).
    The legs between keep their early exits (smooth motion hands them over on the move); the drive
    into the matchload and into the goal always runs to a stop on its point."""
    contact = round(max(CONTACT_IN, float(b.get("push", 0.0) or 0.0) + 1.5), 1)
    for j, s in enumerate(sub):
        if s["kind"] != "moveToPoint":
            continue
        s["strict"] = True
        nxt = next((t["kind"] for t in sub[j + 1:] if t["kind"] not in _CONTACT_SKIP), None)
        s["contactIn"] = contact if nxt in ("pinPickup", "shootToGoal") else 0.0
        if s["contactIn"]:      # the end at the matchload / goal is never handed over early
            s["minSpeed"], s["earlyExitRange"] = 0.0, 0.0
    return sub


def expand_plan(blocks, start):
    """(flat, spans): the blocks as the robot runs them -- every Shoot at goal replaced by the
    blocks it stands for -- and, per original block, its (first, end) range in `flat`."""
    sim = simulate(blocks, tuple(start))
    flat, spans = [], []
    for i, b in enumerate(blocks):
        lo = len(flat)
        if b["kind"] in EXPANDED:
            sub = expand_block(b, sim[i - 1][0] if i > 0 else tuple(start), follow_up(blocks, i),
                               claw_left_open(blocks[:i]))
            strict_drives(sub, b)
            # remember where the expansion came from, so writing the function into autonomous.cpp
            # can leave a marker that Edit auto turns back into this one block
            sub[0]["_shoot"] = json.dumps(without_view(b))
            sub[-1]["_shootEnd"] = True
            flat += sub
        else:
            flat.append(b)
        spans.append((lo, len(flat)))
    return flat, spans


def _wrap_like(v, like):
    """v as an angle in the same style as `like`: -180..180 if that is how it was written, else
    0..360."""
    v %= 360.0
    if like < 0 or 0 <= like <= 180:
        return round(v - 360.0 if v > 180.0 else v, 2)
    return round(v, 2)


FLIP_AXES = {"rotate": (True, True), "mirror": (True, False), "mirror_y": (False, True)}

def flip_plan(blocks, start, mode="rotate"):
    """(blocks, start) for the same plan somewhere else on the field.
    "rotate":   turned half a way round the centre (x, y -> -x, -y, heading + 180). That is how
                the two alliances' sides of this field map onto each other: the red goals land on
                the blue ones and the pins land on pins. Turns and swings keep their direction.
    "mirror":   left and right swapped (x -> -x, heading -> -heading).
    "mirror_y": top and bottom swapped (y -> -y, heading -> 180 - heading).
    A mirror reverses turning, so CW <-> CCW and a swing's locked side swap too."""
    fx, fy = FLIP_AXES[mode]
    reverses = fx != fy
    swap = {"CW": "CCW", "CCW": "CW", "LEFT": "RIGHT", "RIGHT": "LEFT"}
    side_x = {"LEFT": "RIGHT", "RIGHT": "LEFT"}
    side_y = {"TOP": "BOTTOM", "BOTTOM": "TOP"}

    def heading(th):
        if fx and fy:
            return _wrap_like(th + 180.0, th)
        return _wrap_like(-th if fx else 180.0 - th, th)

    out = []
    for b in blocks:
        n = dict(b)
        k = n["kind"]
        if k == "goToMatchload":
            if n.get("avoidList") is not None:
                n["avoidList"] = [[round(0.0 - x, 2) if fx else x, round(0.0 - y, 2) if fy else y]
                                  for x, y in n["avoidList"]]
            if fx:
                n["goalX"] = round(0.0 - n["goalX"], 2)
            if fy:
                n["goalY"] = round(0.0 - n["goalY"], 2)
        if k in HAS_POINT or k in EXPANDED:
            if fx:
                n["x"] = round(0.0 - n["x"], 2)
            if fy:
                n["y"] = round(0.0 - n["y"], 2)
        if k in HAS_HEADING:
            n["theta"] = heading(n["theta"])
        if reverses:
            if n.get("direction") in swap:
                n["direction"] = swap[n["direction"]]
            if n.get("side") in swap:
                n["side"] = swap[n["side"]]
        if k in EXPANDED:
            if "goalSide" in n:             # a corner mirrors one half of its name at a time
                parts = n["goalSide"].split("_")
                if fx:
                    parts = [side_x.get(p, p) for p in parts]
                if fy:
                    parts = [side_y.get(p, p) for p in parts]
                n["goalSide"] = "_".join(parts)
        out.append(n)
    x, y, th = start
    new_start = [round(0.0 - x, 2) if fx else x, round(0.0 - y, 2) if fy else y, heading(th)]
    return out, new_start


def flip_report(blocks):
    """What a flipped plan no longer lines up with: a pin or a goal that is not there."""
    out = []
    for i, b in enumerate(blocks):
        if b["kind"] == "goToPin" and not any(math.hypot(b["x"] - px, b["y"] - py) <= 4.0
                                              for px, py in PINS):
            out.append(f"Block {i + 1} (goToPin): there is no pin near ({b['x']:g}, {b['y']:g}).")
        if b["kind"] == "shootAtGoal" and not any(math.hypot(b["x"] - gx, b["y"] - gy) <= 3.0
                                                  for gx, gy, _c in GOALS):
            out.append(f"Block {i + 1} (shootAtGoal): there is no goal at ({b['x']:g}, "
                       f"{b['y']:g}).")
        if b["kind"] == "goToMatchload" and not any(
                math.hypot(b["goalX"] - gx, b["goalY"] - gy) <= 3.0 for gx, gy, _c in GOALS):
            out.append(f"Block {i + 1} (goToMatchload): there is no goal at ({b['goalX']:g}, "
                       f"{b['goalY']:g}).")
    return out


def shoots_after(blocks, i):
    """Whether the robot shoots to a goal (shootToGoal) from where block i's move leaves it."""
    for b in blocks[i + 1:]:
        if b["kind"] in MOTIONS or b["kind"] in ("goToPin",) + EXPANDED:
            return False
        if b["kind"] == "shootToGoal":
            return True
    return False


def _scored_before(blocks, i):
    """The goal the robot has just scored on when block i, its next move, begins: {(x, y)}."""
    for j in range(i - 1, -1, -1):
        b = blocks[j]
        if b["kind"] in EXPANDED:
            keys = ("x", "y") if b["kind"] == "shootAtGoal" else ("goalX", "goalY")
            return {(float(b[keys[0]]), float(b[keys[1]]))}
        if b["kind"] in MOTIONS:
            if not shoots_after(blocks, j):
                return set()
            return {(gx, gy) for gx, gy, _c in GOALS
                    if math.hypot(b.get("x", 999) - gx, b.get("y", 999) - gy) < 20.0}
    return set()


def route_hazards(blocks, start, ctx=None):
    """Where the simulated robot's body would hit something: [(block index, "wall" or the goal
    (x, y), inches, pose at the worst)], the worst per block and thing. Touching a goal to score
    on it is the point, so it is left out: for a Shoot at goal or Go to matchload block, for a
    move made by hand that shootToGoal follows, and afterwards until the robot has come clear of
    that goal -- unless it then goes further into it than it was to score. Whatever the robot is
    already touching at the start pose is left out too."""
    ctx = ctx or PLAN_CTX
    front, back = (ctx.get(k, ctx["size"][0] / 2.0) for k in ("front", "back"))
    width = ctx["size"][1]
    flat, spans = expand_plan(blocks, tuple(start))
    poses = []
    try:
        simulate(flat, tuple(start), poses=poses)
    finally:
        Robot.recorder = None
    at_wall, at_goals = body_hits([tuple(start)], front, back, width)
    out = []
    scored = {}         # goal the robot is still against from scoring on it -> how deep it was
    last = tuple(start)
    for i, (b, (lo, hi)) in enumerate(zip(blocks, spans)):
        target = {"shootAtGoal": ("x", "y"), "goToMatchload": ("goalX", "goalY")}.get(b["kind"])
        skip = ((float(b[target[0]]), float(b[target[1]])),) if target else ()
        seen = [p for part in poses[lo:hi] for p in part]
        end = seen[-1] if seen else last
        last = end
        touching = body_hits([end], front, back, width)[1]      # where this block leaves it
        if b["kind"] in MOTIONS and shoots_after(blocks, i):
            skip += tuple(touching)
        # a goal it scored on earlier: free of blame until it is clear of it, if no deeper
        for goal, deep in list(scored.items()):
            if goal in skip:
                continue
            depths = [body_hits([p], front, back, width)[1].get(goal, 0.0) for p in seen]
            clear = next((n for n, d in enumerate(depths) if d <= 0.0), None)
            against = depths if clear is None else depths[:clear]
            if max(against, default=0.0) <= deep + HIT_IN:
                if clear is None:
                    skip += (goal,)                             # still against it
                else:
                    seen = seen[:]                              # judged again once it left
                    del scored[goal]
                    left = body_hits(seen[clear:], front, back, width)[1].get(goal, 0.0)
                    if left <= HIT_IN:
                        skip += (goal,)
                    else:
                        seen_goal = max(seen[clear:], key=lambda p: body_hits(
                            [p], front, back, width)[1].get(goal, 0.0))
                        out.append((i, goal, left, seen_goal))
                        skip += (goal,)
            else:
                del scored[goal]                                # it drove further in: say so
        for goal in skip:
            if goal in touching and (target or shoots_after(blocks, i)):
                scored[goal] = max(touching[goal], scored.get(goal, 0.0))
        wall, into = body_hits(seen, front, back, width, skip)
        if wall > max(at_wall, 0.0) + HIT_IN:
            worst = max(seen, key=lambda p: body_hits([p], front, back, width, skip)[0])
            out.append((i, "wall", wall, worst))
        for goal, depth in into.items():
            if depth > at_goals.get(goal, 0.0) + HIT_IN:
                worst = max(seen, key=lambda p: body_hits([p], front, back, width, skip)[1]
                            .get(goal, 0.0))
                out.append((i, goal, depth, worst))
    return out


# ─── Rerouting blocks that hit a wall or a goal ───────────────────────────────
# Only blocks placed by hand: Shoot at goal and Go to matchload plan their own way. Every change is
# tried in the simulator and kept only if the whole plan hits less afterwards. The least drastic
# kind that works wins: turning the other way, then going round, then moving where a move ends.
NUDGE_STEPS_IN = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0)    # how far a target may be moved
NUDGE_DIRECTIONS = 16
REROUTE_BUDGET_S = 45.0
DRIVES = ("moveToPoint", "moveToPose")


def _what(thing):
    return "a wall" if thing == "wall" else f"the goal at ({thing[0]:g}, {thing[1]:g})"


def _score(hazards):
    """What a plan is judged by: how many hits, then how deep they are in all."""
    return len(hazards), sum(h[2] for h in hazards)


def _nudges(blocks, at, radius):
    """`blocks` with the target of block `at` moved `radius` inches, once each way round."""
    for n in range(NUDGE_DIRECTIONS):
        turn = 2 * math.pi * n / NUDGE_DIRECTIONS
        moved = dict(blocks[at], x=round(blocks[at]["x"] + radius * math.sin(turn), 1),
                     y=round(blocks[at]["y"] + radius * math.cos(turn), 1))
        if abs(moved["x"]) <= FIELD_LIMIT and abs(moved["y"]) <= FIELD_LIMIT:
            yield blocks[:at] + [moved] + blocks[at + 1:]


def _detour(blocks, at, pose, ctx):
    """`blocks` with points to drive through put in before the move at `at`, going round the
    goals and clear of the walls; None if the straight way needs no points or there is none."""
    move = blocks[at]
    path = plan_route((pose[0], pose[1]), (move["x"], move["y"]), ctx["size"])
    if not path:
        return None
    forwards = bool(move.get("forwards", True))
    legs = []
    for p in path + [(move["x"], move["y"])]:
        legs += [new_block("turnToPoint", x=round(p[0], 1), y=round(p[1], 1), forwards=forwards),
                 new_block("waitUntilDone")]
        if (p[0], p[1]) != (move["x"], move["y"]):
            legs += [new_block("moveToPoint", x=round(p[0], 1), y=round(p[1], 1),
                               forwards=forwards, maxSpeed=move.get("maxSpeed", 127)),
                     new_block("waitUntilDone")]
    return blocks[:at] + legs + blocks[at:]


def acts_after(blocks, i):
    """What the claw or lift does between block i and the next time the robot moves, or None. A
    move that is followed by one may be meant to reach where it does."""
    for b in blocks[i + 1:]:
        if b["kind"] in MOTIONS or b["kind"] in ("goToPin",) + EXPANDED:
            return None
        if b["kind"] in ("claw", "shootToGoal", "liftToLevel", "liftToAngle", "liftCombo", "clawArmToAngle"):
            return b["kind"]
    return None


def _time_new(blocks, old, start):
    """The blocks a reroute added or changed, each with a timeout that suits it."""
    kept = {id(b) for b in old}
    sim = simulate(blocks, tuple(start))
    for i, b in enumerate(blocks):
        if id(b) not in kept and b["kind"] in TIMED_KINDS:
            b["timeout"] = auto_timeout_ms(b, sim[i - 1][0] if i else tuple(start))
    return blocks


def _candidates(blocks, start, i, ctx):
    """(kind of fix, how far from the plan, new blocks, what changed) to try for a hit during
    block i, the least drastic kinds first."""
    b = blocks[i]
    name = f"Block {i + 1} ({b['kind']})"
    sim = simulate(blocks, tuple(start))
    pose = sim[i - 1][0] if i else tuple(start)
    if b["kind"].startswith(("turn", "swing")):         # the other way round
        if "direction" in b:
            for way in ("CW", "CCW", "AUTO"):
                if way != b["direction"]:
                    yield 0, 0.0, blocks[:i] + [dict(b, direction=way)] + blocks[i + 1:], \
                        f"{name}: turns {way}"
        if "side" in b:
            side = "LEFT" if b["side"] == "RIGHT" else "RIGHT"
            yield 0, 0.1, blocks[:i] + [dict(b, side=side)] + blocks[i + 1:], \
                f"{name}: swings on its {side} side"
    if b["kind"] in DRIVES:
        around = _detour(blocks, i, pose, ctx)
        if around is not None:
            extra = (len(around) - len(blocks)) // 4
            yield 1, 0.0, around, f"{name}: goes round through {extra} new point(s)"
    # move where a drive ends: this one, or for a turn or swing the drive that brought it there
    at = i if b["kind"] in DRIVES else next(
        (j for j in range(i - 1, -1, -1) if blocks[j]["kind"] in DRIVES), None)
    if at is None or blocks[at].get(HIDDEN_KEY):
        return
    label = f"Block {at + 1} ({blocks[at]['kind']})"
    for radius in NUDGE_STEPS_IN:
        for moved in _nudges(blocks, at, radius):
            new = moved[at]
            said = (f"{label}: ends {radius:g} in away, at ({new['x']:g}, {new['y']:g}) instead of "
                    f"({blocks[at]['x']:g}, {blocks[at]['y']:g})")
            acts = acts_after(blocks, at)
            if acts:
                said += (f"  ** CHECK: {acts} comes right after this move, so it may be meant "
                         "to reach there **")
            yield 2, radius, moved, said
    if b["kind"] in DRIVES:                             # go round AND end somewhere else
        for radius in NUDGE_STEPS_IN:
            for moved in _nudges(blocks, i, radius):
                before = simulate(moved[:i], tuple(start))[-1][0] if i else tuple(start)
                around = _detour(moved, i, before, ctx)
                if around is not None:
                    new = moved[i]
                    yield 3, radius, around, (f"{name}: goes round, and ends {radius:g} in away, "
                                              f"at ({new['x']:g}, {new['y']:g})")


def reroute_hits(blocks, start, ctx=None):
    """(new blocks, [what was changed], [what is still hit]) for a plan whose robot would hit a
    wall or a goal. Hidden blocks, Shoot at goal and Go to matchload are never changed. The
    blocks passed in are not modified."""
    ctx = ctx or PLAN_CTX
    blocks = list(blocks)
    changes, gave_up = [], []
    began = time.monotonic()
    hazards = route_hazards(blocks, start, ctx)
    skipped = []                    # (block object, thing) already found to have no fix
    while True:
        todo = next((h for h in hazards
                     if not any(blocks[h[0]] is b and h[1] == t for b, t in skipped)), None)
        if todo is None or time.monotonic() - began > REROUTE_BUDGET_S:
            break
        i, thing, inches, _pose = todo
        b = blocks[i]
        why = None
        if b["kind"] in EXPANDED:
            why = "it plans its own way: try another goal side, or move what comes before it"
        elif b.get(HIDDEN_KEY):
            why = "it is hidden, so it is locked"
        best = None
        if why is None:
            had = _score(hazards)
            for rank, far, trial, said in _candidates(blocks, start, i, ctx):
                if best is not None and rank > best[0][0]:
                    break           # something less drastic already works
                if time.monotonic() - began > REROUTE_BUDGET_S:
                    break
                trial = _time_new([x if any(x is o for o in blocks) else dict(x) for x in trial],
                                  blocks, start)
                left = route_hazards(trial, start, ctx)
                # fewer hits, this one gone, and nothing newly hit anywhere
                if _score(left)[0] >= had[0] or _score(left)[1] > had[1] - 0.3:
                    continue
                if {h[1] for h in left} - {h[1] for h in hazards}:
                    continue
                if any(trial[h[0]] is b and h[1] == thing for h in left):
                    continue
                key = (rank, far, len(left), estimate_seconds(expand_plan(trial, start)[0],
                                                              start)[0])
                if best is None or key < best[0]:
                    best = (key, trial, said, left)
                if rank >= 2 and best[0][1] < far:
                    break           # nudges come nearest first: no further one can beat it
        if best is None:
            if why is None and time.monotonic() - began > REROUTE_BUDGET_S:
                why = "the search ran out of time: apply what there is, then press it again"
            skipped.append((b, thing))
            gave_up.append((b, thing, why or "no safe change was found within "
                            f"{NUDGE_STEPS_IN[-1]:g} in"))
            continue
        _key, blocks, said, hazards = best
        changes.append(said + f"  (clears {_what(thing)})")
    still = []
    for i, thing, inches, _pose in hazards:
        why = next((w for b, t, w in gave_up if blocks[i] is b and t == thing),
                   "ran out of time: press it again")
        still.append(f"Block {i + 1} ({blocks[i]['kind']}) still goes {inches:.1f} in into "
                     f"{_what(thing)}: {why}.")
    return blocks, changes, still


def plan_warnings(blocks, start):
    """Plain-English problems in a plan, found by simulating it: a route that leaves the field or
    runs through a goal, a number that is not a number, a plan longer than the autonomous period.
    A warning is not an error -- the plan may be meant that way -- it is a last look before a run."""
    out = []
    if not blocks:
        return out
    half = FIELD_IN / 2
    for i, b in enumerate(blocks):
        for key in ("x", "y", "theta", "ms", "timeout"):
            v = b.get(key)
            if isinstance(v, float) and not math.isfinite(v):
                out.append(f"Block {i + 1} ({b['kind']}) has an invalid {key}.")
    if any(not math.isfinite(float(v)) for v in start):
        return out + ["The start pose is not a number."]
    sim = simulate(blocks, tuple(start))
    if abs(start[0]) > half or abs(start[1]) > half:
        out.append("The start pose is outside the field.")
    for i, (b, (_pose, shape)) in enumerate(zip(blocks, sim)):
        pts = []
        if shape and shape[0] == "trace":
            pts = shape[1]
        elif shape and shape[0] == "swing":
            pts = shape[5]
        # the target itself too: a move cut short by its timeout may never get there
        target_out = b["kind"] in HAS_POINT and b["kind"] not in POSE_SETTERS and             (abs(b["x"]) > half or abs(b["y"]) > half)
        if target_out or any(abs(x) > half or abs(y) > half for x, y in pts):
            out.append(f"Block {i + 1} ({b['kind']}) takes the robot outside the field.")
        if b["kind"] in ("moveToPoint", "moveToPose") and not shoots_after(blocks, i):
            carried = _scored_before(blocks, i)
            for gx, gy, _c in GOALS:
                if (gx, gy) in carried:
                    continue
                if any(math.hypot(x - gx, y - gy) < GOAL_R for x, y in pts):
                    out.append(f"Block {i + 1} ({b['kind']}) drives through the goal at "
                               f"({gx:g}, {gy:g}).")
                    break
    for i, b in enumerate(blocks):
        if b["kind"] != "goToPin":
            continue
        caught = pin_turn_catches(b, sim[i - 1][0] if i else tuple(start), PLAN_CTX)
        if caught:
            out.append(f"Block {i + 1} (goToPin): turning to face the pin, the robot runs into "
                       f"the goal at ({caught[0]:g}, {caught[1]:g}). Back away first: with Avoid "
                       "goals on, tap the pin again with this block selected.")
    for i, b in enumerate(blocks):
        why = lift_on_way_problem(b) if b["kind"] == "shootAtGoal" else None
        if why:
            out.append(f"Block {i + 1} (shootAtGoal): the lift won't be raised on the way: {why}.")
    half = FIELD_IN / 2
    for i, b in enumerate(blocks):
        if b["kind"] != "goToMatchload":
            continue
        if b.get("avoidPins") and b.get("avoidList") is not None:
            gone = [p for p in b["avoidList"] if not any(same_pin(p, pin) for pin in PINS)]
            if gone:
                out.append(f"Block {i + 1} (goToMatchload): a pin it was told to avoid is no "
                           "longer there (" + ", ".join(f"{x:g}, {y:g}" for x, y in gone)
                           + "). Choose its pins again.")
        if abs(b["x"]) > half or abs(b["y"]) > half:
            out.append(f"Block {i + 1} (goToMatchload): the matchload spot is outside the field.")
        if b["getPinFromIntake"] and matchload_end(b) == "back":
            out.append(f"Block {i + 1} (goToMatchload): it backs into the matchload and then only "
                       "reverses to the goal, so it starts off still heading for the wall.")
        for number in range(cycle_count(b)):
            level = cycle_level(b, number)
            if DROP_LEVELS is not None and level not in DROP_LEVELS:
                which = f", cycle {number + 1}" if cycle_count(b) > 1 else ""
                out.append(f"Block {i + 1} (goToMatchload{which}): {level} has no drop position, "
                           "so nothing is dropped.")
    for i, b in enumerate(blocks):
        if b["kind"] == "goToMatchload" and b.get("avoidPins"):
            hit = pin_touches(b, sim[i - 1][0] if i else tuple(start),
                              then=follow_up(blocks, i))
            if hit:
                out.append(f"Block {i + 1} (goToMatchload): even avoiding pins, the robot may "
                           "touch the pin at "
                           + ", ".join(f"({x:g}, {y:g})" for x, y in hit) + ".")
    for i, what, inches, _pose in route_hazards(blocks, start):
        hit = (f"{inches:.1f} in past a wall" if what == "wall"
               else f"{inches:.1f} in into the goal at ({what[0]:g}, {what[1]:g})")
        out.append(f"Block {i + 1} ({blocks[i]['kind']}): the robot's body goes {hit}.")
    for i, b in enumerate(blocks):
        if b["kind"] != "goToMatchload" or cycle_count(b) < 2:
            continue
        name = f"Block {i + 1} (goToMatchload, {cycle_count(b)} cycles)"
        # only a cycle with another after it leaves the arm where the next pickup finds it
        armed = [(n + 1, cycle_level(b, n)) for n in range(cycle_count(b) - 1)
                 if COMBO_LEVELS is None or cycle_level(b, n) in COMBO_LEVELS]
        if armed:
            out.append(f"{name}: " + ", ".join(f"cycle {n} ({level})" for n, level in armed)
                       + " runs an arm combo, and the claw arm is not put back before the next "
                         "pickup.")
        if float(b.get("backOffIn", 8.0)) <= 0:
            out.append(f"{name}: back off after is 0, so it turns while still against the goal.")
    homing = None       # the number of an async Home lift nothing has waited for yet
    for i, b in enumerate(blocks):
        if b["kind"] == "homeLift":
            homing = i if b.get("waitLift") == "NO" else None
        elif homing is not None and b["kind"] in ("liftToLevel", "liftToAngle", "liftCombo", "shootToGoal",
                                                  "goToPin", "shootAtGoal"):
            out.append(f"Block {i + 1} ({b['kind']}) uses the lift while block {homing + 1} may "
                       "still be homing it: untick Async there.")
            homing = None
        elif b["kind"] in ("liftWait", "pinPickup", "goToMatchload"):
            homing = None
    flat, _spans = expand_plan(blocks, tuple(start))
    if len(flat) > ROBOT_MAX_STEPS:
        out.append(f"The plan is {len(flat)} robot steps and the robot holds {ROBOT_MAX_STEPS}: "
                   "use fewer cycles.")
    total = estimate_seconds(flat, start)[0]
    if total > AUTO_PERIOD_S:
        out.append(f"The estimated time is {total:.1f} s, over the {AUTO_PERIOD_S:.0f} s "
                   "autonomous period.")
    return out


# ─── Sections: a stretch of blocks saved once and inserted into any plan ──────
# An inserted section is an ordinary, independent copy. Its targets are field coordinates and are
# never shifted (they belong to goals and pins), so it also records where the robot was when the
# section began: inserted anywhere else, its first leg is not the one that was drawn.
SECTIONS_DIR = os.path.join(HERE, "sections")
SECTION_GAP_IN, SECTION_GAP_DEG = 6.0, 15.0     # further off than this is worth asking about


HIDDEN_KEY = "viewHidden"       # on a block: not drawn on the map and not to be grabbed there


# -- saved stall-reset poses: measured once, picked by name in any plan --
RESET_POSES_PATH = os.path.join(HERE, "reset_poses.json")   # {"name": [x, y, theta], ...}


def load_reset_poses(path=None):
    """{name: (x, y, theta)}: the poses saved for the stall reset, in the order they were saved.
    No file = none saved yet. An entry that is not three numbers is skipped; a file that is not
    JSON at all raises ValueError (so it is never quietly overwritten with less)."""
    try:
        with open(path or RESET_POSES_PATH, encoding="utf-8") as f:
            data = json.load(f)
    except FileNotFoundError:
        return {}
    except json.JSONDecodeError as err:
        raise ValueError(f"{os.path.basename(path or RESET_POSES_PATH)} is not valid JSON: {err}")
    poses = {}
    for name, pose in (data.items() if isinstance(data, dict) else ()):
        if isinstance(pose, list) and len(pose) == 3 and all(
                isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pose):
            poses[str(name)] = tuple(float(v) for v in pose)
    return poses


def _write_reset_poses(poses, path=None):
    write_text_atomic(path or RESET_POSES_PATH,
                      json.dumps({n: [round(v, 2) for v in p] for n, p in poses.items()}, indent=2))


def save_reset_pose(name, pose, path=None):
    """Save (or replace) the pose `name` = (x, y, theta). The heading is kept in 0..360."""
    name = name.strip()
    if not name:
        raise ValueError("a saved pose needs a name")
    x, y, th = (float(v) for v in pose)
    poses = load_reset_poses(path)
    poses[name] = (x, y, th % 360.0)
    _write_reset_poses(poses, path)
    return name


def delete_reset_pose(name, path=None):
    poses = load_reset_poses(path)
    if poses.pop(name, None) is not None:
        _write_reset_poses(poses, path)


def saved_pose_name(pose, poses):
    """The name of the saved pose that `pose` = (x, y, theta) is (within 0.05 each), or None."""
    px, py, pth = (float(v) for v in pose)
    for name, (x, y, th) in poses.items():
        if abs(px - x) < 0.05 and abs(py - y) < 0.05 and abs(angle_err(th, pth)) < 0.05:
            return name
    return None


def reset_pose_name(b, poses):
    """The name of the saved pose block `b` is set to, or None."""
    return saved_pose_name((b["x"], b["y"], b["theta"]), poses)


# -- saved start poses: where the robot is put down at the start of a routine, picked by name --
# (kept apart from the stall reset's wall spots, in the same {"name": [x, y, theta]} file format)
START_POSES_PATH = os.path.join(HERE, "start_poses.json")


def load_start_poses(path=None):
    return load_reset_poses(path or START_POSES_PATH)


def save_start_pose(name, pose, path=None):
    return save_reset_pose(name, pose, path or START_POSES_PATH)


def delete_start_pose(name, path=None):
    delete_reset_pose(name, path or START_POSES_PATH)


def plan_json(start, blocks, waypoints):
    """The plan as it is saved in tools/plans/*.json."""
    return {"start": list(start), "blocks": [without_view(b) for b in blocks],
            "waypoints": [[p[0], p[1], p[2] if len(p) > 2 else CURVE] + list(p[3:4]) for p in waypoints]}


def copy_name(stem, taken):
    """A name for a copy of the plan `stem` that is not in `taken` (plan files and autonomous.cpp
    functions): stem_copy, stem_copy2, stem_copy3, ... A copy of a copy is numbered on, not
    stem_copy_copy."""
    base = auto_function_name(re.sub(r"_copy\d*$", "", stem) or "plan") + "_copy"
    taken = {auto_function_name(t) for t in taken}
    name, n = base, 1
    while name in taken:
        n += 1
        name = f"{base}{n}"
    return name


def without_view(b):
    """Block `b` without what is only about how the window shows it. A hidden block is still
    part of the plan: this keeps the hiding out of saved files."""
    return {k: v for k, v in b.items() if k != HIDDEN_KEY}


def make_section(blocks, start, first, last):
    """{"entry": [x, y, heading], "blocks": [...]}: a copy of blocks[first..last], and the pose the
    robot starts them from. The waitUntilDone belonging to the last one comes with it."""
    if not 0 <= first <= last < len(blocks):
        raise ValueError("that is not a range of blocks in this plan")
    while last + 1 < len(blocks) and blocks[last + 1]["kind"] == "waitUntilDone":
        last += 1
    pose = simulate(blocks[:first], tuple(start))[-1][0] if first else start
    return {"entry": [round(float(v), 2) for v in pose],
            "blocks": [without_view(b) for b in copy.deepcopy(blocks[first:last + 1])]}


def section_name(text):
    """`text` as a section's name (it is also the file's name), or ValueError."""
    name = text.strip()
    if not re.fullmatch(r"[A-Za-z0-9 _()-]+", name):
        raise ValueError("use letters, numbers, spaces, - _ ( ) in a section's name")
    return name


def section_path(name):
    return os.path.join(SECTIONS_DIR, section_name(name) + ".json")


def list_sections():
    try:
        files = os.listdir(SECTIONS_DIR)
    except OSError:
        return []
    return sorted((f[:-5] for f in files if f.endswith(".json")), key=str.lower)


def save_section(name, section):
    path = section_path(name)
    os.makedirs(SECTIONS_DIR, exist_ok=True)
    write_text_atomic(path, json.dumps(section, indent=2))


def load_section(name):
    """The saved section. All or nothing: a file with anything wrong in it raises ValueError
    rather than giving back a route with blocks quietly missing."""
    with open(section_path(name), encoding="utf-8") as f:
        data = json.load(f)

    def number(v):
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)

    entry = data.get("entry") if isinstance(data, dict) else None
    if not (isinstance(entry, list) and len(entry) == 3 and all(map(number, entry))):
        raise ValueError("it has no valid entry pose")
    saved = data.get("blocks")
    if not (isinstance(saved, list) and saved):
        raise ValueError("it has no blocks")
    blocks = []
    for i, b in enumerate(saved):
        kind = b.get("kind") if isinstance(b, dict) else None
        if kind not in KINDS:
            raise ValueError(f"block {i + 1} is of an unknown kind ({kind!r})")
        block = new_block(kind, **{k: v for k, v in b.items() if k != "kind"})
        for key in KIND_PARAMS[kind]:
            if PARAM_SPEC[key][1] in ("num", "int") and not number(block[key]):
                raise ValueError(f"block {i + 1} ({kind}) has an invalid {key}")
        later = block.get("cycleLevels")
        if later is not None and not (isinstance(later, list) and all(
                isinstance(n, str) and (n in LIFT_LEVELS or n in LEGACY_LEVELS) for n in later)):
            raise ValueError(f"block {i + 1} ({kind}) has an invalid list of cycle levels")
        for name in ("cycleGoalSpeeds", "cycleMatchSpeeds"):
            speeds = block.get(name)
            if speeds is not None and not (isinstance(speeds, list)
                                           and all(map(number, speeds))):
                raise ValueError(f"block {i + 1} ({kind}) has an invalid list of cycle speeds")
        picked = block.get("avoidList")
        if picked is not None and not (isinstance(picked, list) and all(
                isinstance(p, list) and len(p) == 2 and all(map(number, p)) for p in picked)):
            raise ValueError(f"block {i + 1} ({kind}) has an invalid list of pins to avoid")
        blocks.append(block)
    return {"entry": list(entry), "blocks": blocks}


def insert_position(blocks, selected):
    """Where new blocks go: after the selected one (the end if none is), but never between a
    movement and its waitUntilDone."""
    at = len(blocks) if selected is None else min(selected + 1, len(blocks))
    while at < len(blocks) and blocks[at]["kind"] == "waitUntilDone":
        at += 1
    return at


def section_gap(blocks, start, at, section):
    """(inches, degrees) between where the robot is at index `at` of the plan and where the
    section was recorded from, if that is enough to matter; else None. An empty plan takes the
    section's own start, and a section opening with setPose says where it is itself."""
    if not blocks or section["blocks"][0]["kind"] in POSE_SETTERS:
        return None
    x, y, th = simulate(blocks[:at], tuple(start))[-1][0] if at else start
    ex, ey, eth = section["entry"]
    d = math.hypot(x - ex, y - ey)
    a = abs(angle_err(eth, th))
    return (d, a) if d > SECTION_GAP_IN or a > SECTION_GAP_DEG else None


AUTOSAVE_PATH = os.path.join(HERE, ".autosave_plan.json")   # the unsaved plan, kept every 30 s
AUTOSAVE_MS = 30000

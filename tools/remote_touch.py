#!/usr/bin/env python3
"""
Remote Touch -- the V5 brain's DRIVER MENU, on your laptop.

    python tools/remote_touch.py            connect to the brain over the USB cable
    python tools/remote_touch.py --demo     no robot: a pretend brain, to try it out
    python tools/remote_touch.py --debug    also print every line to / from the robot
    python tools/remote_touch.py --port COM5   use this serial port instead of looking for it

Needs pyserial (pip install pyserial). Close `pros terminal` and the lift tuner first -- only one
program can hold the brain's USB port.

WHAT YOU SEE
    A copy of whatever the driver menu shows on the brain (home, motor temps, the motor test),
    drawn at twice the size. Click a card or button and the brain reacts as if you had tapped its
    screen. The full-screen tools (PID tuning, path planner, lift tuner, intake tuner) cannot be
    mirrored; the window says which one is open and offers "Leave tool". For the lift and intake
    tuners it also has "Open lift tuner window", which hands the USB port over to tools/lift_tuner.py.

OPENING THE MENU ON THE ROBOT
    Hold DPAD-LEFT on the controller as driver control starts (or set START_IN_DRIVER_MENU in
    src/main.cpp). This window shows "waiting" until the menu is open.

HOW IT WORKS (robot side: the "Laptop link" section of src/driver_menu.cpp)
    robot -> laptop   RUI|HOME|label~sub;..           the cards
                      RUI|TEMPS|title:name,temp,conn,over;..#title:..
                      RUI|TEST_CONFIRM|   RUI|TEST_RUN|done|aborted|label,port,rev,state;..
                      RUI|IMU|phase|heading|raw|scale|turns|at rest|new scale|footer   (IMU CALIBRATION page)
                      RUI|TOOL|PID|       RUI|DRIVE|
    laptop -> robot   TOUCH x y   a tap on the brain screen (480 x 240)
                      LEAVE       leave the open tool, same as holding the screen's top-right corner
                      RATE ms     how often the robot sends (default 150)
    The drawing code below is a twin of the draw*() functions in src/driver_menu.cpp (same
    coordinates and colours). If you change one, change the other.
"""

import argparse
import math
import os
import queue
import re
import subprocess
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import messagebox

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import lift_tuner as lt  # noqa: E402  (palette, widgets and the USB helpers)
import odometry_health
import robot_health
from tracking_calibration import CalibrationPanel, parse_odometry
from vexcom_link import VexcomLink, find_vexcom, is_controller_port  # noqa: E402  (laptop plugged into the controller)

C = lt.C

# -- the brain's screen: palette and layout (twin of src/driver_menu.cpp) ------------------------
W, H = 480, 240
BG, CARD, CYAN, ORANGE, GREEN = 0x0A0A0F, 0x161B22, 0x00F0FF, 0xFF8C00, 0x2ECC71
RED, GRAY, AXIS, FOOTER, WHITE = 0xFF4D4D, 0x777777, 0x2D2D38, 0x18181F, 0xFFFFFF
WARM_C, HOT_C = 45, 55   # dashboard::WARM_C / HOT_C
GRID_X0, GRID_X1, GRID_Y0, ROW_H, GAP, COLS = 15, 465, 58, 37, 3, 3
BACK = (396, 14, 468, 40)
# The DISTANCE page (src/distance_diag.cpp): same rectangles as on the brain, so a click is the same tap.
D_COUNTERS, D_CLAW = (196, 57, 339, 81), (345, 57, 466, 81)
D_TEST_RESET = (286, 14, 388, 40)    # sends RESET to the ESP32 and checks it restarts (kTestReset)
D_MINUS, D_PLUS = (12, 181, 40, 209), (116, 181, 144, 209)
D_SET, D_OFFSET, D_DEFAULT = (150, 181, 212, 209), (220, 181, 380, 209), (388, 181, 466, 209)
# its number pad for typing an offset (keys 0..11: 1 2 3 4 5 +/- / 6 7 8 9 0 DEL)
D_PAD, D_PAD_VALUE = (5, 55, 475, 214), (190, 61, 466, 89)
D_PAD_CANCEL, D_PAD_OK = (14, 172, 236, 208), (244, 172, 466, 208)
D_PAD_LABELS = ("1", "2", "3", "4", "5", "+/-", "6", "7", "8", "9", "0", "DEL")
D_PAD_HINT = "Added to every reading: 40 mm inside the robot = -40, 10 mm sticking out = +10."
DISTANCE_HPP = os.path.join(HERE, "..", "include", "distance_diag.hpp")
# The IMU CALIBRATION page (src/imu_calibration.cpp): same rectangles as on the brain.
I_WIDE, I_HALF = (15, 168, 465, 206), ((15, 168, 235, 206), (245, 168, 465, 206))
I_THIRD = ((15, 168, 155, 206), (165, 168, 305, 206), (315, 168, 465, 206))
PLAN_STATES = ["IDLE", "RUNNING", "DONE", "CANCELLED"]   # the brain's order (src/laptop_plan.cpp)
D_STATES = ["NO DATA", "BAD DATA", "STALE", "SENSOR NOT FOUND", "OUT OF RANGE", "OK"]  # the brain's State order
D_MAX_MM = 2000   # MAX_RANGE_MM in src/distance_diag.cpp: full range bar, and the highest REF
D_NAMES = ("LEFT", "BACK", "CLAW")   # DISTANCE_SENSOR_NAMES (for the demo; the brain sends its own)
D_DEFAULT_OFFSETS = (-74, -204, -60)             # DISTANCE_DEFAULT_OFFSETS_MM (for the demo)
START = (150, 160, 330, 205)
TOOL_NAMES = {"PID": "PID TUNING", "PLANNER": "PATH PLANNER", "LIFT": "LIFT TUNER", "INTAKE": "INTAKE TUNER",
              "DISTANCE": "DISTANCE SENSOR", "ODOM": "ODOM SETUP", "CODE": "CODE PLANNER",
              "IMU": "IMU CALIBRATION"}
HOME_ITEMS = [("DRIVE", "joystick driving"), ("PID TUNING", "angular + lateral"), ("PATH PLANNER", "drive to a point"),
              ("CODE PLANNER", "type steps, run"),
              ("TEST MOTORS", "drivetrain, 2 s each"), ("LIFT TUNER", "levels, combos, angles"),
              ("MOTOR MONITOR", "live RPM"), ("MOTOR TEMPS", "every motor, live"),
              ("DISTANCE", "sensor check + calibrate"), ("ODOM SETUP", "pose, trackers, calibrate"),
              ("IMU CALIBRATION", "heading + inertial scale")]


def hx(c):
    return f"#{c:06X}"


def in_rect(r, x, y):
    return r[0] <= x <= r[2] and r[1] <= y <= r[3]


def item_rect(i):
    col_w = (GRID_X1 - GRID_X0 - (COLS - 1) * GAP) // COLS
    x0 = GRID_X0 + (i % COLS) * (col_w + GAP)
    y0 = GRID_Y0 + (i // COLS) * (ROW_H + GAP)
    return (x0, y0, x0 + col_w, y0 + ROW_H)


# -- parsing the robot's RUI lines ----------------------------------------------------------------
D_KEYS = ("state", "card", "fps", "frames", "bad", "shown", "raw", "offset", "default", "ref", "claw", "can_set",
          "is_note")
D_CARD_KEYS = ("card", "shown", "raw", "offset", "default")


def parse_distance(raw):
    """The DISTANCE line (src/distance_diag.cpp): 13 numbers, then <selected sensor>|<cards>|<pad>|, then the
    footer (free text). d["pad"] is what has been typed on the number pad, None while it is closed. Older brains
    send no pad (and before the three-sensor page, no sensor and no cards either: that becomes one card)."""
    f = raw.split("|", 16)
    if len(f) >= 16:
        pad, footer = (f[15], f[16]) if len(f) == 17 else ("", f[15])
        d = {k: int(v) for k, v in zip(D_KEYS, f[:13])}
        d["sel"], d["footer"] = int(f[13]), footer
        d["pad"] = pad[1:] if pad.startswith("K") else None
        d["cards"] = []
        for chunk in filter(None, f[14].split(";")):
            name, *nums = chunk.split(",")
            if len(nums) != len(D_CARD_KEYS):
                raise ValueError(chunk)
            d["cards"].append(dict(name=name, **{k: int(v) for k, v in zip(D_CARD_KEYS, nums)}))
        if not 0 <= d["sel"] < len(d["cards"]):
            raise ValueError(f[13])
        return d
    f = raw.split("|", 13)
    if len(f) < 14:
        raise ValueError(raw)
    d = {k: int(v) for k, v in zip(D_KEYS, f[:13])}
    d["sel"], d["footer"], d["pad"] = 0, f[13], None
    d["cards"] = [dict(name="VL53L0X", **{k: d[k] for k in D_CARD_KEYS})]
    return d


def pad_key_rect(k):
    """A number pad key's rectangle: padKey() in src/distance_diag.cpp."""
    x0, y0 = 14 + (k % 6) * 76, 96 + (k // 6) * 38
    return (x0, y0, x0 + 70, y0 + 32)


def pad_press(typed, k):
    """padPress() in src/distance_diag.cpp: what the number pad's key k makes of the typed text."""
    neg = typed.startswith("-")
    if k == 5:
        return typed[1:] if neg else "-" + typed
    if k == 11:
        return typed[:-1]
    d = D_PAD_LABELS[k]
    digits = typed[1:] if neg else typed
    if digits == "0":
        return typed[:-1] + d
    return typed + d if len(digits) < 4 else typed


OFFSETS_RE = re.compile(r"(constexpr\s+int\s+DISTANCE_DEFAULT_OFFSETS_MM\s*\[\s*3\s*\]\s*=\s*\{)([^}]*)(\})")


def write_distance_offsets(offsets, path=DISTANCE_HPP):
    """Writes the offsets (mm, in the order LEFT, BACK, CLAW) into DISTANCE_DEFAULT_OFFSETS_MM in include/distance_diag.hpp; sensors
    not given keep what the file has. Returns (old, new) as lists of the array's text. Raises OSError / ValueError."""
    with open(path, encoding="utf-8", newline="") as f:
        src = f.read()
    m = OFFSETS_RE.search(src)
    if not m:
        raise ValueError(f"couldn't find DISTANCE_DEFAULT_OFFSETS_MM in {os.path.normpath(path)}")
    old = [p.strip() for p in m.group(2).split(",")]
    if len(old) != 3:
        raise ValueError(f"DISTANCE_DEFAULT_OFFSETS_MM does not have 3 values: {m.group(2)}")
    new = list(old)
    for i, v in enumerate(offsets[:3]):
        new[i] = str(int(v))
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(src[:m.start(2)] + ", ".join(new) + src[m.end(2):])
    return old, new


def distance_card_rect(i, n):
    """A sensor card's rectangle: cardRect() in src/distance_diag.cpp."""
    w = (465 - 15 - (n - 1) * 8) // n
    x0 = 15 + i * (w + 8)
    return (x0, 88, x0 + w, 170)


def parse_rui(line):
    """'RUI|TEMPS|...' -> (screen, data) with the data already split into Python structures."""
    parts = line.rstrip("\r\n").split("|", 2)
    if len(parts) < 2 or parts[0] != "RUI":
        return None
    screen, raw = parts[1], parts[2] if len(parts) > 2 else ""
    try:
        if screen == "HOME":
            items = [tuple(x.split("~", 1)) for x in raw.split(";") if x]
            return screen, [(a, b) for a, b in items]
        if screen == "MOTORS":
            groups = []
            for section in raw.split("#"):
                rows = []
                for item in section.split(";"):
                    port, rpm, status = item.split(",")
                    if status not in MOTOR_STATES:
                        return None
                    rows.append((int(port), int(rpm), status))
                groups.append(rows)
            return (screen, groups) if len(groups) == 5 else None
        if screen == "TEMPS":
            sections = []
            for sec in filter(None, raw.split("#")):
                title, motors = sec.split(":", 1)
                rows = []
                for mo in filter(None, motors.split(";")):
                    name, temp, conn, over = mo.split(",")
                    rows.append((name, float(temp), conn == "1", over == "1"))
                sections.append((title, rows))
            return screen, sections
        if screen == "TEST_RUN":
            done, aborted, rows = (raw.split("|", 2) + ["", ""])[:3]
            tests = []
            for t in filter(None, rows.split(";")):
                label, port, rev, state, rpm, ms = t.split(",")
                tests.append((label, int(port), rev == "1", int(state), int(rpm), int(ms)))
            return screen, (done == "1", aborted == "1", tests)
        if screen == "TOOL":
            return screen, raw.split("|")[0]
        if screen == "PLANNER":
            f = raw.split("|", 7)
            if len(f) < 7:
                return None
            status, block, count = int(f[0]), int(f[1]), int(f[2])
            x, y, th = float(f[3]), float(f[4]), float(f[5])
            pts = []
            for chunk in filter(None, f[6].split(";")):
                px, py = chunk.split(",")
                point = float(px), float(py)
                if all(map(math.isfinite, point)):
                    pts.append(point)
            sample = odometry_health.parse_sample(f[7]) if len(f) > 7 else None
            return screen, {"status": status, "block": block, "count": count, "x": x, "y": y,
                            "theta": th, "path": pts, "sample": sample}
        if screen == "PID_TUNER":   # <mode>,<sel>,<digitExp>,<aP,aI,aD>,<lP,lI,lD>,<busy>,<cal>|<label>,<over>,<settle>,<err>,<ms>
            gains, _, res = raw.partition("|")
            v = [float(x) for x in gains.split(",")]
            if len(v) != 11:
                return None
            pid = {"mode": int(v[0]), "sel": int(v[1]), "digitExp": int(v[2]), "angular": v[3:6], "lateral": v[6:9],
                   "busy": v[9] == 1, "calibrating": v[10] == 1}
            r = res.split(",")
            result = (r[0], float(r[1]), int(r[2]), float(r[3]), int(r[4])) if len(r) == 5 else None
            return screen, {"screen": "PID_TUNER", "pid": pid, "result": result}
        if screen == "DISTANCE":
            return screen, parse_distance(raw)
        if screen == "IMU":   # phase|heading|raw|scale|turns|at rest|new scale|footer text
            f = raw.split("|", 7)
            if len(f) < 8:
                return None
            return screen, {"phase": int(f[0]), "heading": float(f[1]), "raw": float(f[2]), "scale": float(f[3]),
                            "turns": float(f[4]), "settled": f[5] == "1", "new_scale": float(f[6]), "footer": f[7]}
        if screen == "ODOM":
            return screen, parse_odometry(raw)
        return screen, raw
    except ValueError:
        return None


# -- the mirror ---------------------------------------------------------------------------------------
class Mirror(tk.Canvas):
    """The brain's 480x240 screen, redrawn at k times the size. Clicks are reported in brain pixels."""

    def __init__(self, parent, k, on_tap):
        super().__init__(parent, width=W * k, height=H * k, bg=hx(BG), highlightthickness=1,
                         highlightbackground=C.field_edge, cursor="hand2")
        self.k, self.on_tap = k, on_tap
        # The brain's own font is a condensed one; use a condensed face here too when there is one.
        fams = set(tkfont.families(self))
        self.family = next((f for f in ("Bahnschrift SemiCondensed", "Bahnschrift Condensed", "Arial Narrow") if f in fams),
                           lt.UI_FONT)
        self._fonts = {}
        self.bind("<Button-1>", self._click)

    def _click(self, e):
        x, y = max(0, min(W - 1, int(e.x / self.k))), max(0, min(H - 1, int(e.y / self.k)))
        self.on_tap(x, y)
        r = lt.S(14)
        ring = self.create_oval(e.x - r, e.y - r, e.x + r, e.y + r, outline=hx(CYAN), width=2)
        self.after(260, lambda: self.delete(ring))

    # primitives, all in brain pixels
    def rrect(self, x0, y0, x1, y1, r, fill, outline=""):
        k = self.k
        r = min(r, (x1 - x0) / 2, (y1 - y0) / 2)
        pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1, x1 - r, y1, x0 + r, y1, x0, y1,
               x0, y1 - r, x0, y0 + r, x0, y0]
        self.create_polygon([p * k for p in pts], smooth=True, fill=hx(fill), outline=hx(outline) if outline else "")

    def rect(self, x0, y0, x1, y1, fill):
        self.create_rectangle(x0 * self.k, y0 * self.k, x1 * self.k, y1 * self.k, fill=hx(fill), outline="")

    def dot(self, cx, cy, r, fill):
        k = self.k
        self.create_oval((cx - r) * k, (cy - r) * k, (cx + r) * k, (cy + r) * k, fill=hx(fill), outline="")

    def _font(self, px):
        if px not in self._fonts:
            self._fonts[px] = tkfont.Font(family=self.family, size=-px, weight="bold")
        return self._fonts[px]

    def text(self, x, y, s, color, size=12, anchor="nw", max_w=None):
        """Text at (x, y) in brain pixels. It shrinks until it fits max_w (default: the screen's right edge)."""
        px = max(1, int(size * self.k))
        if max_w is None and anchor == "nw":
            max_w = W - x - 6
        if max_w:
            while px > 6 * self.k and self._font(px).measure(s) > max_w * self.k:
                px -= 1
        self.create_text(x * self.k, y * self.k, text=s, fill=hx(color), anchor=anchor, font=self._font(px))

    def header(self, title, crumb=None, back=False):
        self.delete("all")
        self.rect(0, 0, W, H, BG)
        self.rrect(5, 5, 475, 50, 8, CYAN)
        self.text(20, 9 if crumb else 14, title, 0x000000, 19)
        if crumb:
            self.text(20, 31, crumb, 0x1A1A1A, 12)
        if back:
            self.rrect(BACK[0], BACK[1], BACK[2], BACK[3], 6, BG)
            self.text(BACK[0] + 12, BACK[1] + 6, "< BACK", 0xCCCCCC, 12)

    def footer(self, s, color):
        self.rect(0, 218, W, H, FOOTER)
        self.text(10, 222, s, color, 12)

    # screens
    def show(self, screen, data):
        getattr(self, "draw_" + screen.lower(), self.draw_other)(data)

    def draw_wait(self, data):
        self.header("DRIVER MENU", "waiting for the brain")
        self.text(20, 80, "No driver menu yet.", WHITE, 19)
        self.text(20, 112, "On the controller, hold DPAD-LEFT as driver control starts.", GRAY, 12)
        self.text(20, 130, "(Or set START_IN_DRIVER_MENU in src/main.cpp.)", GRAY, 12)

    def draw_home(self, items):
        self.header("DRIVER MENU")
        for i, (label, sub) in enumerate(items):
            x0, y0, x1, y1 = item_rect(i)
            self.rrect(x0, y0, x1, y1, 8, CARD, AXIS)
            self.rrect(x0, y0, x0 + 5, y1, 3, CYAN)
            self.text(x0 + 14, y0 + 2, label, WHITE, 15, max_w=x1 - 13 - (x0 + 14))   # clear of the ">"
            self.text(x0 + 14, y1 - 17, sub, GRAY, 11, max_w=x1 - x0 - 24)
            self.text(x1 - 12, y0 + 3, ">", CYAN, 12)
        self.footer("To leave a tool, hold the top-right corner of this screen for 1 second.", GRAY)

    @staticmethod
    def temp_color(conn, over, temp):
        if not conn:
            return GRAY
        if over or temp >= HOT_C:
            return RED
        return ORANGE if temp >= WARM_C else CYAN

    def draw_motors(self, data):
        self.header("MOTOR MONITOR", "live RPM, driving stays on", True)
        self.text(20, 90, "Live RPM on the laptop", WHITE, 19)
        self.text(20, 126, "See the Motor monitor window for individual readings.", CYAN)
        self.footer("Click BACK or Leave tool to return to the driver menu.", GRAY)

    def draw_temps(self, sections):
        self.header("MOTOR TEMPS", None, True)
        left, right, gap, per_row, tile_h, pitch = 15, 465, 6, 5, 38, 53
        tile_w = (right - left - (per_row - 1) * gap) // per_row
        hottest, missing = 0.0, False
        for s, (title, rows) in enumerate(sections):
            label_y = 55 + s * pitch
            self.text(left, label_y, title, ORANGE if title.startswith("RIGHT") else CYAN, 12)
            for i, (name, temp, conn, over) in enumerate(rows[:per_row]):
                x, y = left + i * (tile_w + gap), label_y + 15
                col = self.temp_color(conn, over, temp)
                self.rrect(x, y, x + tile_w, y + tile_h, 5, CARD, AXIS)
                self.dot(x + tile_w - 9, y + 9, 4, col)
                self.text(x + 7, y + 3, name, GRAY, 12)
                self.text(x + 7, y + 17, f"{temp:.1f}°C" if conn else "no motor", col, 12)
                hottest = max(hottest, temp) if conn else hottest
                missing = missing or not conn
                frac = max(0.0, min(1.0, (temp - 20.0) / 50.0)) if conn else 0.0
                bx, by, bw = x + 7, y + tile_h - 7, tile_w - 14
                self.rrect(bx, by, bx + bw, by + 4, 2, AXIS)
                if bw * frac >= 4:
                    self.rrect(bx, by, bx + bw * frac, by + 4, 2, col)
        self.footer(f"hottest {hottest:.1f}°C" + ("   (a motor is not answering)" if missing else ""),
                    RED if hottest >= HOT_C else (ORANGE if hottest >= WARM_C else CYAN))

    def draw_test_confirm(self, data):
        self.header("TEST MOTORS", "drivetrain only", True)
        self.text(20, 68, "Put the robot on blocks first.", WHITE, 19)
        self.text(20, 98, "The drive motors turn one at a time, 2 seconds each.", GRAY, 12)
        self.text(20, 116, "Every wheel should roll forward. If one rolls backward, flip", GRAY, 12)
        self.text(20, 134, "the sign of its port in main.cpp. BACK stops the test.", GRAY, 12)
        self.rrect(*START, 8, CARD, CYAN)
        self.text(240, 172, "START", GREEN, 19, "n")

    def draw_test_run(self, data):
        done, aborted, tests = data
        self.header("TEST MOTORS", "done" if done else "running...", True)
        left, gap, top, tile_h, pitch = 15, 8, 71, 25, 29
        tile_w = (465 - left - gap) // 2
        per_side = sum(1 for t in tests if t[0].startswith("L"))   # column 1: left drive, column 2: right
        self.text(left, 54, "LEFT DRIVE", CYAN, 12)
        self.text(left + tile_w + gap, 54, "RIGHT DRIVE", ORANGE, 12)
        answered = failed = 0
        for i, (label, port, rev, state, rpm, ms) in enumerate(tests):
            col = 0 if i < per_side else 1
            x, y = left + col * (tile_w + gap), top + (i - col * per_side) * pitch
            edge = CYAN if state == 1 else (RED if state == 3 else AXIS)
            self.rrect(x, y, x + tile_w, y + tile_h, 5, CARD, edge)
            self.text(x + 8, y + 5, f"{label}  P{port}{' rev' if rev else ''}", WHITE, 12)
            status = {1: f"{max(0, 2000 - ms) / 1000:.1f} s  {rpm} rpm", 2: f"OK  {rpm} rpm",
                      3: "NO ANSWER"}.get(state, "")
            self.text(x + tile_w - 8, y + 5, status, RED if state == 3 else (GREEN if state == 2 else CYAN), 12, "ne")
            if state == 1:
                self.rect(x + 8, y + tile_h - 4, x + 8 + (tile_w - 16) * min(ms, 2000) / 2000, y + tile_h - 2, CYAN)
            answered += state == 2
            failed += state == 3
        if aborted:
            msg = f"stopped. {answered} answered, {failed} did not."
        elif done:
            msg = f"{answered} of {len(tests)} motors answered." + ("  Check the red ones." if failed else "")
        else:
            msg = f"testing {answered + failed + 1} of {len(tests)}...  wheel should roll forward"
        self.footer(msg, RED if failed else (GREEN if done else CYAN))

    def draw_tool(self, name):
        self.header(TOOL_NAMES.get(name, name), "open on the brain")
        self.rrect(20, 66, 460, 190, 8, CARD, AXIS)
        self.text(36, 84, f"{TOOL_NAMES.get(name, name)} is open on the brain.", WHITE, 19)
        self.text(36, 116, "Its screen cannot be mirrored here. Use the controller on the robot.", GRAY, 12, max_w=416)
        self.text(36, 134, "Leave it with the button below, or hold the top-right corner of the brain screen.", GRAY, 12, max_w=416)

    def draw_distance(self, d):
        """The brain's DISTANCE page, drawn from the 'RUI|DISTANCE|...' line. Every button is where it is on the brain."""
        st = d["state"]
        state_col = GREEN if st == 5 else (ORANGE if st in (2, 4) else RED)
        self.header("DISTANCE", "VL53L0X on smart port 2", True)
        self.rrect(*D_TEST_RESET, 6, BG)
        self.text(D_TEST_RESET[0] + 10, D_TEST_RESET[1] + 6, "TEST RESET", ORANGE, 12)
        if d["pad"] is not None:
            self.distance_pad(d)
            self.footer(d["footer"], GREEN if d["is_note"] == 1 else 0xCCCCCC)
            return
        # status pill, link numbers (a click resets them), claw
        self.rrect(15, 57, 190, 81, 8, state_col)
        self.text(102, 61, D_STATES[st] if 0 <= st < len(D_STATES) else "?", 0x000000, 14, "n")
        self.rrect(*D_COUNTERS, 8, BG, AXIS)
        self.text((D_COUNTERS[0] + D_COUNTERS[2]) // 2, 62, f"{d['fps']}/s  {d['frames']} frames  {d['bad']} bad", GRAY, 12, "n",
                  max_w=D_COUNTERS[2] - D_COUNTERS[0] - 8)
        claw = d["claw"] == 1
        self.rrect(*D_CLAW, 8, GREEN if claw else AXIS)
        self.text((D_CLAW[0] + D_CLAW[2]) // 2, 61, "CLAW ON" if claw else "CLAW OFF", 0x000000 if claw else WHITE, 14, "n")
        # one card per sensor (tap one to calibrate it), like the brain
        cards = d["cards"]
        for i, c in enumerate(cards):
            self.distance_card(distance_card_rect(i, len(cards)), c, i == d["sel"], len(cards) == 1)
        # calibration panel: REF - / +, SET REF, the offset field (a click opens the number pad), DEFAULT
        self.rrect(5, 176, 475, 214, 8, CARD, AXIS)
        for r, label in ((D_MINUS, "-"), (D_PLUS, "+")):
            self.rrect(*r, 6, AXIS)
            self.text((r[0] + r[2]) // 2, r[1] + 7, label, WHITE, 14, "n")
        self.text((D_MINUS[2] + D_PLUS[0]) // 2, 189, f"REF {d['ref']} mm", WHITE, 12, "n", max_w=D_PLUS[0] - D_MINUS[2] - 2)
        self.rrect(*D_SET, 6, GREEN if d["can_set"] else AXIS)
        self.text((D_SET[0] + D_SET[2]) // 2, D_SET[1] + 8, "SET REF", 0x000000 if d["can_set"] else GRAY, 12, "n")
        self.rrect(*D_OFFSET, 6, BG, CYAN)
        self.text(D_OFFSET[0] + 10, D_OFFSET[1] + 7, "OFFSET", GRAY, 12)
        self.text(D_OFFSET[2] - 10, D_OFFSET[1] + 7, f"{d['offset']:+d} mm", WHITE if d["default"] else ORANGE, 12, "ne")
        self.rrect(*D_DEFAULT, 6, AXIS)
        self.text((D_DEFAULT[0] + D_DEFAULT[2]) // 2, D_DEFAULT[1] + 8, "DEFAULT", GRAY if d["default"] else ORANGE, 12, "n")
        footer_col = {1: GREEN, 2: ORANGE}.get(d["is_note"], GRAY if st == 5 else state_col)
        if d["is_note"] == 1 and d["footer"].startswith("FAIL"):
            footer_col = RED
        self.footer(d["footer"], footer_col)

    def distance_pad(self, d):
        """The number pad for typing the selected sensor's offset: drawPad() in src/distance_diag.cpp. Until a key is
        pressed the field shows the sensor's offset now, in gray (a placeholder)."""
        typed, c = d["pad"], d["cards"][d["sel"]]
        self.rrect(*D_PAD, 8, CARD, CYAN)
        self.text(16, 64, f"{c['name']} OFFSET", CYAN, 16, max_w=D_PAD_VALUE[0] - 24)
        self.rrect(*D_PAD_VALUE, 6, BG, CYAN if typed else AXIS)
        value = f"{typed} mm" if typed else f"{c['offset']:+d} mm"
        self.text(D_PAD_VALUE[2] - 12, D_PAD_VALUE[1] + 4, value, WHITE if typed else GRAY, 16, "ne")
        for k, label in enumerate(D_PAD_LABELS):
            r = pad_key_rect(k)
            self.rrect(*r, 6, AXIS)
            self.text((r[0] + r[2]) // 2, r[1] + 6, label, CYAN if k in (5, 11) else WHITE, 16, "n")
        self.rrect(*D_PAD_CANCEL, 6, AXIS)
        self.text((D_PAD_CANCEL[0] + D_PAD_CANCEL[2]) // 2, D_PAD_CANCEL[1] + 11, "CANCEL", WHITE, 12, "n")
        self.rrect(*D_PAD_OK, 6, GREEN)
        self.text((D_PAD_OK[0] + D_PAD_OK[2]) // 2, D_PAD_OK[1] + 11, "OK (save)" if typed else "OK (keep)", 0x000000, 12, "n")

    def distance_card(self, r, c, selected, wide):
        """One sensor's card: drawCard() in src/distance_diag.cpp (one wide card, or up to three narrow ones)."""
        x0, y0, x1, y1 = r
        cs = c["card"]
        valid = cs == 5
        self.rrect(x0, y0, x1, y1, 8, CARD, CYAN if selected else AXIS)
        self.text(x0 + 12, y0 + 8, c["name"], CYAN if selected else WHITE, 12, max_w=x1 - x0 - 24)
        tag = "OK" if valid else {4: "OUT OF RANGE", 3: "NO SENSOR"}.get(cs, "NO DATA")
        accent = GREEN if valid else (RED if cs == 3 else (ORANGE if cs == 4 else GRAY))
        if wide:
            self.text(x1 - 12, y0 + 8, tag, accent, 12, "ne")
        else:
            self.text(x0 + 12, y0 + 46, tag, accent, 12, max_w=x1 - x0 - 24)
        big = f"{c['shown']}" if valid else "--"
        size = 34 if wide else 24
        self.text(x0 + 12, y0 + (22 if wide else 20), big, WHITE if valid else GRAY, size, max_w=120 if wide else 90)
        big_w = min(self._font(max(1, int(size * self.k))).measure(big) / self.k, 120 if wide else 90)
        self.text(x0 + 12 + big_w + 6, y0 + (38 if wide else 30), "mm", GRAY, 12)
        raw = f"raw {c['raw']}" if c["raw"] >= 0 else "raw --"
        offset_col = GRAY if c["default"] else ORANGE
        if wide:
            self.text(x0 + 200, y0 + 26, raw, GRAY, 12)
            self.text(x0 + 310, y0 + 26, f"offset {c['offset']:+d} mm", offset_col, 12)
        else:
            self.text(x0 + 12, y0 + 59, raw, GRAY, 12, max_w=70)
            self.text(x1 - 12, y0 + 59, f"{c['offset']:+d} mm", offset_col, 12, "ne")
        # range bar, scaled to MAX_RANGE_MM
        bx0, bx1 = x0 + 12, x1 - 12
        by, bh = (y1 - 16, 6) if wide else (y1 - 7, 4)
        self.rect(bx0, by, bx1, by + bh, AXIS)
        if valid:
            w = max(2, int((bx1 - bx0) * min(c["shown"], D_MAX_MM) / D_MAX_MM))
            self.rect(bx0, by, bx0 + w, by + bh, GREEN)

    def draw_imu(self, d):
        """The brain's IMU CALIBRATION page, drawn from the 'RUI|IMU|...' line. Every button is where it is on the brain,
        so a click is the same tap (< and > jog the robot 1 degree each)."""
        phase, ready = d["phase"], d["settled"]

        def button(r, label, accent, enabled=True):
            self.rrect(*r, 8, CARD, AXIS)
            self.rrect(r[0], r[1], r[0] + 5, r[3], 3, accent if enabled else GRAY)
            self.text((r[0] + r[2]) // 2, r[1] + 8, label, WHITE if enabled else GRAY, 15, "n")
        self.header("IMU CALIBRATION", "inertial scale", True)
        self.rrect(15, 58, 235, 160, 8, CARD, AXIS)
        self.text(27, 64, "HEADING", GRAY, 11)
        self.text(27, 80, f"{d['heading']:.1f}°" if d["heading"] >= 0 else "--", WHITE, 26)
        self.text(27, 120, f"raw rotation  {d['raw']:.1f}°", GRAY, 11)
        self.text(27, 138, f"scale in use  {d['scale']:.3f}", GRAY, 11)
        self.rrect(245, 58, 465, 160, 8, CARD, AXIS)
        if phase == 0:
            self.text(257, 66, "READY", CYAN, 15)
            for i, t in enumerate(("Robot on a flat floor, front", "lined up with a tape mark.",
                                   "It spins 10 turns by itself.")):
                self.text(257, 92 + 16 * i, t, GRAY, 11)
            button(I_WIDE, "START CALIBRATION", ORANGE)
        elif phase == 1:
            self.text(257, 66, f"TURN {d['turns']:.1f} / 10", ORANGE, 15)
            self.rrect(257, 100, 453, 112, 5, AXIS)
            self.rrect(257, 100, 257 + max(8, int(196 * d["turns"] / 10)), 112, 5, ORANGE)
            self.text(257, 124, "Keep clear of the robot.", GRAY, 11)
            button(I_WIDE, "STOP", RED)
        elif phase == 2:
            self.text(257, 66, "ALIGN" if ready else "STOPPING", CYAN if ready else ORANGE, 15)
            for i, t in enumerate(("Get the robot exactly onto", "its start mark: tap < > for 1°,",
                                   "hold to keep turning, or stick.")):
                self.text(257, 92 + 16 * i, t, GRAY, 11)
            button(I_THIRD[0], "<", CYAN, ready)
            button(I_THIRD[1], ">", CYAN, ready)
            button(I_THIRD[2], "CALCULATE", GREEN, ready)
        else:
            change = (d["new_scale"] / d["scale"] - 1) * 100 if d["scale"] else 0.0
            self.text(257, 66, "NEW SCALE", GREEN, 15)
            self.text(257, 88, f"{d['new_scale']:.3f}", WHITE, 26)
            self.text(257, 132, f"was {d['scale']:.3f}  ({change:+.2f}%)", GRAY, 11)
            button(I_HALF[0], "APPLY & SAVE", GREEN)
            button(I_HALF[1], "DISCARD", RED)
        self.footer(d["footer"], GRAY)

    def draw_planner(self, d):
        self.header("PATH PLANNER", "map planner on the laptop", True)
        self.rrect(15, 58, 465, 160, 8, CARD, AXIS)
        self.text(27, 66, "Plan on the robot", GRAY, 12)
        st = PLAN_STATES[d["status"]] if 0 <= d["status"] < len(PLAN_STATES) else "?"
        self.text(27, 84, st, GREEN if st == "RUNNING" else (RED if st == "CANCELLED" else WHITE), 28)
        self.text(300, 68, f"{d['count']} block{'' if d['count'] == 1 else 's'}", WHITE, 12)
        if st == "RUNNING" and d["block"] >= 0:
            self.text(300, 88, f"now: block {d['block'] + 1} of {d['count']}", GREEN, 12)
        self.text(27, 112, f"x {d['x']:.1f}   y {d['y']:.1f}   heading {d['theta']:.0f}", CYAN, 12)
        for i, (name, code) in enumerate(zip(("IMU", "Vertical", "Horizontal"), d["health"])):
            label, color = odometry_health.STATES[code]
            self.text(27 + 145 * i, 137, f"{name}  {label}", int(color[1:], 16), 12)
        self.rrect(15, 168, 205, 206, 6, AXIS)
        self.text(110, 180, "BRAIN EDITOR", WHITE, 12, "n")
        self.footer("The planner window on the laptop has the map. Closed it? Tap PATH PLANNER again.", GRAY)

    def draw_drive(self, data):
        self.header("DRIVER MENU", "closed")
        self.text(20, 80, "The robot is driving.", WHITE, 19)
        self.text(20, 112, "To open the menu again, hold DPAD-LEFT as driver control starts.", GRAY, 12)

    def draw_pid_tuner(self, data):
        self.header("PID TUNER", "open on the brain", True)
        self.text(20, 84, "The PID Tuner window is open on the laptop.", WHITE, 14)
        self.text(20, 110, "Type gains, run tests and watch the graph there.", GRAY, 12)
        pid = data["pid"]
        if pid["calibrating"]:
            self.footer("CALIBRATING -- keep the robot still", ORANGE)
        else:
            self.footer("running -- graph in the PID Tuner window" if pid["busy"] else "idle", GRAY)

    def draw_other(self, data):
        self.header("DRIVER MENU", "unknown screen")


# how long without a screen update before the link counts as lost; short gaps happen after a run
SILENCE_LIMIT_S = 6.0
BUSY_S = 1.0        # a gap longer than this between looks is the window's doing, not the robot's


# -- links ----------------------------------------------------------------------------------------------
class Link(lt.SerialLink):
    """The USB link: like the lift tuner's, but it keeps the menu's RUI lines."""

    def __init__(self, port, debug=False):
        self.debug = debug
        self.pid_lines = queue.Queue()
        super().__init__(port)

    def _read(self):
        stream = lt.PacketStream()
        while not self.stop:
            try:
                raw = self.ser.read(self.ser.in_waiting or 1)
            except Exception:
                self.dead = True
                return
            for line in stream.feed(raw) if raw else []:
                if line.startswith(("RUI|", "HEALTH|")):
                    if self.debug:
                        print("<", line)
                    self.lines.put(line)
                elif line.startswith(("PID|", "CSV,", "LOG|")):   # PID tuner stream / run recording
                    self.pid_lines.put(line.rstrip("\r\n"))

    def send(self, lines):
        if self.debug:
            for line in lines:
                print(">", line)
        super().send(lines)


class FakeRobot:
    """A pretend brain with the same menu, for --demo and the tests."""
    name = "demo"
    port = "demo"

    def __init__(self):
        self.lines = queue.Queue()
        self.dead = False
        self.screen, self.tool = "HOME", ""
        self.plan, self.plan_status, self.plan_block = [], 0, -1
        self.pose, self.trail, self.run = [0.0, 0.0, 0.0], [], None
        self.dist = dict(ref=100, offsets=list(D_DEFAULT_OFFSETS), sel=0, claw=0, frames=412, bad=0, raws=[412, 655, 73],
                         note="", note_until=0.0, pad=None)
        self.imu = dict(phase=0, scale=355.43, raw=0.0, turns=0.0, new_scale=0.0, t0=0.0)
        self.sent = []
        self.t_state = 0.0
        self.t_health = 0.0
        self.t_test = None
        self.tests = [(f"{p}{i + 1}", port, rev, 0) for p, ports in
                      (("L", [-8, 9, 10, -11, 12]), ("R", [-3, 4, -5, 6, -7]))
                      for i, port, rev in ((i, abs(x), x < 0) for i, x in enumerate(ports))]

    def send(self, lines):
        for line in lines:
            self.sent.append(line)
            parts = line.split()
            if parts and parts[0] == "TOUCH" and len(parts) == 3:
                self._tap(int(parts[1]), int(parts[2]))
            elif parts and parts[0] == "LEAVE" and self.screen in ("TOOL", "DISTANCE", "PLANNER", "ODOM", "MOTORS", "IMU"):
                self.screen = "HOME"
            elif self.screen == "PLANNER":
                self._planner_line(line)

    def _tap(self, x, y):
        if self.screen == "HOME":
            for i in range(len(HOME_ITEMS)):
                if in_rect(item_rect(i), x, y):
                    label = HOME_ITEMS[i][0]
                    if label == "DRIVE":
                        self.screen = "DRIVE"
                    elif label == "MOTOR MONITOR":
                        self.screen = "MOTORS"
                    elif label == "MOTOR TEMPS":
                        self.screen = "TEMPS"
                    elif label == "TEST MOTORS":
                        self.screen = "TEST_CONFIRM"
                    elif label in ("DISTANCE", "DISTANCE SENSOR"):
                        self.screen = "DISTANCE"
                    elif label == "ODOM SETUP":
                        self.screen = "ODOM"
                    elif label == "IMU CALIBRATION":
                        self.screen = "IMU"
                    elif label == "PATH PLANNER":
                        self.screen = "PLANNER"
                    else:
                        self.screen, self.tool = "TOOL", {"PID TUNING": "PID", "PATH PLANNER": "PLANNER",
                                                          "LIFT TUNER": "LIFT", "INTAKE TUNER": "INTAKE",
                                                          "CODE PLANNER": "CODE",
                                                          "DISTANCE": "DISTANCE"}[label]
        elif self.screen == "DISTANCE":
            self._tap_distance(x, y)
        elif self.screen == "IMU":
            self._tap_imu(x, y)
        elif self.screen == "PLANNER":
            if in_rect(BACK, x, y):
                self.screen = "HOME"
        elif self.screen in ("MOTORS", "TEMPS", "TEST_RUN", "TEST_CONFIRM") and in_rect(BACK, x, y):
            self.screen, self.t_test = "HOME", None
        elif self.screen == "TEST_CONFIRM" and in_rect(START, x, y):
            self.screen, self.t_test = "TEST_RUN", time.time()
            self.tests = [(a, b, c, 0) for a, b, c, _ in self.tests]

    def _tap_imu(self, x, y):
        """A pretend IMU CALIBRATION page: START runs 10 turns in a few seconds, then it waits to be aligned."""
        m = self.imu
        if in_rect(BACK, x, y) and m["phase"] != 1:
            self.screen = "HOME"
        elif m["phase"] == 0 and in_rect(I_WIDE, x, y):
            m.update(phase=1, t0=time.time(), turns=0.0, raw=0.0)
        elif m["phase"] == 1 and in_rect(I_WIDE, x, y):
            m.update(phase=0)
        elif m["phase"] == 2:
            if in_rect(I_THIRD[0], x, y):
                m["raw"] -= 1.0 * m["scale"] / 360
            elif in_rect(I_THIRD[1], x, y):
                m["raw"] += 1.0 * m["scale"] / 360
            elif in_rect(I_THIRD[2], x, y):
                m.update(phase=3, new_scale=abs(m["raw"]) / 10)
        elif m["phase"] == 3:
            if in_rect(I_HALF[0], x, y):
                m.update(phase=0, scale=m["new_scale"])
            elif in_rect(I_HALF[1], x, y):
                m.update(phase=0)

    def _imu_line(self):
        m = self.imu
        if m["phase"] == 1:
            m["turns"] = min(10.0, (time.time() - m["t0"]) / 4.0 * 10)   # 10 turns take 4 s here
            m["raw"] = m["turns"] * m["scale"]
            if m["turns"] >= 10:
                m.update(phase=2, raw=3604.0)
        foot = {0: "Line the robot up with a mark, then tap START.", 1: "Spinning 10 turns. STOP or B aborts.",
                2: "Tap < > to jog 1°, or hold. Then CALCULATE.",
                3: "Check the result, then APPLY & SAVE or DISCARD."}[m["phase"]]
        return (f"RUI|IMU|{m['phase']}|{(m['raw'] * 360 / m['scale']) % 360:.1f}|{m['raw']:.1f}|{m['scale']:.3f}|"
                f"{m['turns']:.2f}|{1 if m['phase'] == 2 else 0}|{m['new_scale']:.3f}|{foot}")

    def _tap_distance(self, x, y):
        d, now = self.dist, time.time()

        def note(text):
            d["note"], d["note_until"] = text, now + 3
        sel = d["sel"]
        if in_rect(BACK, x, y):
            self.screen, d["pad"] = "HOME", None
            return
        if d["pad"] is not None:   # the number pad covers the page: only its keys count
            for k in range(len(D_PAD_LABELS)):
                if in_rect(pad_key_rect(k), x, y):
                    d["pad"] = pad_press(d["pad"], k)
            if in_rect(D_PAD_CANCEL, x, y):
                d["pad"] = None
            elif in_rect(D_PAD_OK, x, y):
                if any(ch.isdigit() for ch in d["pad"]):
                    d["offsets"][sel] = max(-1000, min(1000, int(d["pad"])))
                    note(f"{D_NAMES[sel]} offset set to {d['offsets'][sel]:+d} mm (saved)")
                else:
                    note(f"{D_NAMES[sel]} offset unchanged ({d['offsets'][sel]:+d} mm)")
                d["pad"] = None
            return
        for i in range(len(D_NAMES)):
            if in_rect(distance_card_rect(i, len(D_NAMES)), x, y):
                d["sel"] = i
        if in_rect(D_OFFSET, x, y):
            d["pad"] = ""
        elif in_rect(D_CLAW, x, y):
            d["claw"] ^= 1
            note("Claw ON (by hand)" if d["claw"] else "Claw OFF (by hand)")
        elif in_rect(D_MINUS, x, y):
            d["ref"] = max(20, d["ref"] - 10)
        elif in_rect(D_PLUS, x, y):
            d["ref"] = min(D_MAX_MM, d["ref"] + 10)
        elif in_rect(D_SET, x, y):
            d["offsets"][sel] = d["ref"] - d["raws"][sel]
            note(f"{D_NAMES[sel]} offset set to {d['offsets'][sel]:+d} mm (saved)")
        elif in_rect(D_DEFAULT, x, y):
            d["offsets"][sel] = D_DEFAULT_OFFSETS[sel]
            note(f"{D_NAMES[sel]} offset back to the default {D_DEFAULT_OFFSETS[sel]:+d} mm (saved)")
        elif in_rect(D_COUNTERS, x, y):
            d["frames"] = d["bad"] = 0
            note("Counters reset")

    def _distance_line(self):
        d, now = self.dist, time.time()
        raws = [max(0, int(r + 6 * math.sin(now * 2 + i))) for i, r in enumerate(d["raws"])]  # targets that wobble a little
        shown = [max(0, r + o) for r, o in zip(raws, d["offsets"])]
        default = [1 if o == o0 else 0 for o, o0 in zip(d["offsets"], D_DEFAULT_OFFSETS)]
        d["frames"] += 3
        if now > d["note_until"]:
            d["note"] = ""
        if d["note"] == "" and shown[2] <= 60 and not d["claw"]:    # the auto-claw (CLAW sensor), like the brain's page
            d["claw"], d["note"], d["note_until"] = 1, "In the claw (0-10 mm): claw ON", now + 3
        pad = "" if d["pad"] is None else "K" + d["pad"]
        footer = d["note"] or (D_PAD_HINT if d["pad"] is not None else
                               "Working. Sensor not at the robot's edge? Tap OFFSET and type how far.")
        cards = ";".join(f"{n},5,{s},{r},{o},{df}" for n, s, r, o, df in zip(D_NAMES, shown, raws, d["offsets"], default))
        s = d["sel"]
        return (f"RUI|DISTANCE|5|5|20|{d['frames']}|{d['bad']}|{shown[s]}|{raws[s]}|{d['offsets'][s]}|{default[s]}|"
                f"{d['ref']}|{d['claw']}|1|{1 if d['note'] else 0}|{s}|{cards}|{pad}|{footer}")

    def _planner_line(self, line):
        """What the real brain does with the planner's commands (src/laptop_plan.cpp), roughly, at demo speed."""
        p = line.split()
        if p[:2] == ["PLAN", "CLEAR"] and self.plan_status != 1:
            self.plan, self.plan_status, self.plan_block = [], 0, -1
        elif p[:2] == ["PLAN", "ADD"] and len(p) == 15:
            self.plan.append([float(v) for v in p[2:]])
        elif p[:2] == ["PLAN", "RUN"] and self.plan:
            self.run = {"i": 0, "t0": time.time(), "from": list(self.pose)}
            self.plan_status, self.trail = 1, []
        elif p[:2] == ["PLAN", "STOP"] and self.plan_status == 1:
            self.plan_status, self.run = 3, None
        elif p[0] == "POSE" and len(p) == 4 and self.plan_status != 1:
            self.pose, self.trail = [float(p[1]), float(p[2]), float(p[3])], []

    def _planner_tick(self):
        r = self.run
        if not r or self.plan_status != 1:
            return
        if r["i"] >= len(self.plan):
            self.plan_status, self.run = 2, None
            return
        self.plan_block = r["i"]
        k, x, y, th, ms = (int(self.plan[r["i"]][0]), *self.plan[r["i"]][1:4], self.plan[r["i"]][4])
        dist = math.hypot(x - r["from"][0], y - r["from"][1]) if k in (4, 5) else 0.0
        dur = max(0.4, ms / 1000.0) if k == 6 else (max(1.0, dist / 20.0) if k <= 5 else 0.05)   # ~20 in / s
        u = min(1.0, (time.time() - r["t0"]) / dur)
        if k in (4, 5):
            self.pose[0] = r["from"][0] + (x - r["from"][0]) * u
            self.pose[1] = r["from"][1] + (y - r["from"][1]) * u
            self.trail.append((self.pose[0], self.pose[1]))
        elif k == 7:
            self.pose = [x, y, th]
        if u >= 1.0:
            r["i"] += 1
            r["t0"], r["from"] = time.time(), list(self.pose)

    def _planner_state(self):
        pts = ";".join(f"{a:.1f},{b:.1f}" for a, b in self.trail[-120:])
        return (f"RUI|PLANNER|{self.plan_status}|{self.plan_block}|{len(self.plan)}|"
                f"{self.pose[0]:.2f}|{self.pose[1]:.2f}|{self.pose[2]:.2f}|{pts}|{int(time.monotonic())},GGG")

    def _line(self):
        s = self.screen
        if s == "PLANNER":
            self._planner_tick()
            return self._planner_state()
        if s == "DISTANCE":
            return self._distance_line()
        if s == "IMU":
            return self._imu_line()
        if s == "ODOM":
            values = ",".join(["nan"] + ["0"] * 14)
            return (f"RUI|ODOM|0,{int(time.monotonic() * 1000)},0,0,0,0,nan,nan,nan,nan,nan"
                    f"|Connect to the brain to calibrate.||{values}|{values}")
        if s == "HOME":
            return "RUI|HOME|" + ";".join(f"{a}~{b}" for a, b in HOME_ITEMS)
        if s == "MOTORS":
            rpm = round(125 + 50 * math.sin(time.monotonic()))
            ports = ((8, 9, 10, 11, 12), (3, 4, 5, 6, 7), (14, 18), (17, 16), (19,))
            def sample(port):
                if port == 4: return "4,0,R"
                if port == 10: return "10,35,S"
                if port == 19: return "19,0,X"
                if port in (14, 18): return f"{port},0,I"
                return f"{port},{rpm},G"
            return "RUI|MOTORS|" + "#".join(";".join(map(sample, group)) for group in ports)
        if s == "TEMPS":
            t = time.time()
            sec = lambda title, prefix, ports: title + ":" + ";".join(
                f"{prefix} P{p},{35 + 12 * abs(math.sin(t / 9 + p)):.1f},{0 if (prefix == 'R' and p == 6) else 1},0"
                for p in ports)
            return "RUI|TEMPS|" + "#".join([sec("LEFT DRIVETRAIN", "L", [8, 9, 10, 11, 12]),
                                            sec("RIGHT DRIVETRAIN", "R", [3, 4, 5, 6, 7]),
                                            sec("LIFT, INTAKE, CLAW ARM", "M", [14, 18, 17, 16, 19])])
        if s == "TEST_CONFIRM":
            return "RUI|TEST_CONFIRM|"
        if s == "TEST_RUN":
            elapsed = time.time() - self.t_test
            step = int(elapsed / 2.3)   # 2 s spinning + a short pause, like the brain
            ms = min(2000, int((elapsed - step * 2.3) * 1000))
            done = step >= len(self.tests)
            rows = []
            for i, (label, port, rev, _) in enumerate(self.tests):
                state = 0 if i > step else (1 if i == step and not done else (3 if label == "R3" else 2))
                rpm = 140 if state in (1, 2) else 0
                rows.append(f"{label},{port},{1 if rev else 0},{state},{rpm},{ms if state == 1 else 0}")
            return f"RUI|TEST_RUN|{1 if done else 0}|0|" + ";".join(rows)
        if s == "TOOL":
            return f"RUI|TOOL|{self.tool}|"
        return "RUI|DRIVE|"

    def tick(self):
        now = time.time()
        if now - self.t_state >= 0.15:
            self.t_state = now
            self.lines.put(self._line())
        if self.screen == "PLANNER" and now - self.t_health >= 0.5:
            self.t_health = now
            payload = (f"HEALTH|{int(now * 1000) & 0xffffffff}|P|GGGG|O|86|1100|"
                       "3G;4R;5G;6G;7G#8G;9G;10S;11G;12G#14I;18I#17I;16I#19X"
                       "|GOF|38;41;40;39;37#42;47;44;40;39#33;34#31;32#-1")
            self.lines.put(f"{payload}|*{sum(map(ord, payload)) % 256:02X}")

    def close(self):
        pass


class PlannerLink:
    """What the planner window sends commands through (it calls ._send(text))."""

    def __init__(self, app):
        self.app = app

    def _send(self, cmd, *_a, **_k):
        if self.app.link:
            self.app.link.send([cmd])


# -- the window ---------------------------------------------------------------------------------------------
MOTOR_STATES = {
    "I": ("Idle", "#a9b8c6"), "C": ("Coasting", "#a9b8c6"),
    "G": ("Running", "#63e5ae"), "A": ("Starting", "#83ccff"),
    "S": ("Slow", "#ffd078"), "R": ("Stalled", "#ff8984"), "X": ("Offline", "#deadef"),
}


class MotorWindow(tk.Toplevel):
    def __init__(self, app):
        super().__init__(app)
        self.title("Motor monitor")
        self.resizable(False, False)
        self.configure(bg=C.base)
        def close():
            self.withdraw()
            if app.link:
                app.send("LEAVE")

        self.protocol("WM_DELETE_WINDOW", close)
        header = tk.Frame(self, bg=C.base)
        header.pack(fill="x", padx=24, pady=(16, 4))
        tk.Label(header, text="Motor monitor", font=lt.fnt(22, "bold"), bg=C.base, fg=C.text).pack(side="left")
        lt.Btn(header, "Driver menu", lambda: app.send("LEAVE"), variant="quiet").pack(side="right")
        self.summary = tk.Label(self, bg=C.base, fg=C.muted, font=lt.fnt(11))
        self.summary.pack(anchor="w", padx=26, pady=(0, 8))
        # Drive banks flank the lift, intake and claw in a top-down schematic.
        self.map = tk.Canvas(self, width=604, height=410, bg=C.base, highlightthickness=0)
        self.map.pack(padx=12, pady=(0, 14))
        self.demo = app.demo

    def render(self, groups):
        c = self.map
        c.delete("all")
        c.create_polygon(92, 28, 265, 28, 302, 13, 339, 28, 512, 28,
                         512, 391, 92, 391, fill="#182331", outline="#354b60", width=2)
        faults = sum(state in ("S", "R", "X") for group in groups for _, _, state in group)
        self.summary.configure(text=("Demo robot" if self.demo else "Controller active") +
                               f"   /   {faults} to check   /   Motor speed in RPM")
        layout = (("LEFT DRIVE", 10, 8), ("RIGHT DRIVE", 412, 8),
                  ("LIFT", 211, 26), ("INTAKE", 211, 182), ("CLAW ARM", 211, 334))
        for (title, x, y), rows in zip(layout, groups):
            c.create_text(x + 8, y, text=title, anchor="nw", fill="#bed1df", font=("Segoe UI", -12, "bold"))
            for i, (port, rpm, state) in enumerate(rows):
                top = y + 20 + (72 if title.endswith("DRIVE") else 58) * i
                label, color = MOTOR_STATES[state]
                c.create_rectangle(x, top, x + 181, top + 52, fill="#101923", outline="#395063")
                c.create_rectangle(x, top, x + 4, top + 52, fill=color, outline="")
                c.create_text(x+14, top+9, text=f"P{port:02}", anchor="nw", fill="#aec0d1", font=("Consolas", -14))
                c.create_text(x+14, top+29, text=label, anchor="nw", fill=color, font=("Segoe UI", -13, "bold"))
                c.create_text(x+168, top+26, text=str(rpm) if state != "X" else "—", anchor="e",
                              fill=color, font=("Consolas", -26, "bold"))


class App(lt.tk.Tk):
    def __init__(self, demo=False, debug=False, port=None):
        super().__init__()
        lt.init_look(self)
        self.demo, self.debug, self.port = demo, debug, port
        self.title("Remote Touch — Driver Menu")
        self.configure(bg=C.base)
        self.link, self.tuner_proc = None, None
        self.retry_job = None
        self.screen, self.data, self.last_line, self.last_rui = "WAIT", None, None, 0.0
        self.last_odom = self.last_odom_ping = 0.0
        self.odom_online = False
        self.motor_window = None
        self.motor_seen = 0
        self.planner = None
        self.health_stamp = None
        self.health_seen = 0.0
        self.pid_tuner = None
        self._log_backlog = []          # LOG| lines that arrived before the planner window existed
        self._polled_at = None          # when poll() last finished
        self._opening = None            # (thread, result, port) while a link is being opened
        self._closing = None            # the thread closing the last link
        k = max(1, round(2 * lt.SCALE))
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)

        bar = tk.Frame(self, bg=C.panel)
        bar.grid(row=0, column=0, sticky="ew")
        inner = tk.Frame(bar, bg=C.panel)
        inner.pack(fill="x", padx=lt.S(20), pady=lt.S(10))
        tk.Label(inner, text="Remote touch", bg=C.panel, fg=C.text, font=lt.fnt(lt.T["title"], "bold")).pack(side="left")
        conn = tk.Frame(inner, bg=C.panel)
        conn.pack(side="left", padx=(lt.S(24), 0))
        self.dotConn = lt.dot(conn, C.panel)
        self.dotConn.pack(side="left", padx=(0, lt.S(8)))
        self.lblConn = tk.Label(conn, text="Connecting…", bg=C.panel, fg=C.warning, font=lt.fnt(lt.T["body"], "bold"))
        self.lblConn.pack(side="left")
        lt.paint_dot(self.dotConn, C.warning)
        lt.Btn(inner, "Reconnect", self.connect, icon="refresh", variant="quiet", tip="Reconnect to the brain.").pack(side="right")
        tk.Frame(bar, bg=C.line, height=1).pack(fill="x")

        body = tk.Frame(self, bg=C.base)
        body.grid(row=1, column=0, padx=lt.S(20), pady=lt.S(16), sticky="nsew")
        self.mirror = Mirror(body, k, self.tap)
        self.mirror.pack()
        self.actions = tk.Frame(body, bg=C.base)
        self.actions.pack(side="bottom", fill="x", pady=(lt.S(12), 0))
        self.calibration = CalibrationPanel(body, self.send)
        self.lblScreen = tk.Label(self.actions, text="", bg=C.base, fg=C.muted, font=lt.fnt())
        self.lblScreen.pack(side="left")
        self.btnTuner = lt.Btn(self.actions, "Open lift tuner window", self.open_tuner, icon="go",
                               tip="Hands the USB port to tools/lift_tuner.py. Close that window to come back here.")
        self.btnLeave = lt.Btn(self.actions, "Leave tool", lambda: self.send("LEAVE"), icon="stop", variant="quiet",
                               tip="Back to the driver menu (same as holding the brain screen's top-right corner).")
        self.btnSaveOffsets = lt.Btn(self.actions, "Save offsets to code", self.save_distance_offsets, icon="save",
                                     tip="Writes every sensor's offset, as the brain has it now, into "
                                         "DISTANCE_DEFAULT_OFFSETS_MM in include/distance_diag.hpp. Build and upload "
                                         "afterwards: the code's offsets then replace the SD card's.")
        self.note_until = 0.0   # a note in the bottom bar stays this long before the screen's own hint comes back
        self.bind("<Key>", self._key)

        bar2 = tk.Frame(self, bg=C.panel)
        bar2.grid(row=2, column=0, sticky="ew")
        tk.Frame(bar2, bg=C.line, height=1).pack(fill="x")
        self.lblNote = tk.Label(bar2, text="Click the picture like the brain's touchscreen.", bg=C.panel, fg=C.muted,
                                font=lt.fnt(), anchor="w")
        self.lblNote.pack(fill="x", padx=lt.S(20), pady=lt.S(7))

        self.mirror.show("WAIT", None)
        self.connect()
        self.after(40, self.poll)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _on_close(self):
        # closing this window takes the planner with it, even a hidden one: give it a say first
        if self.planner is None or self.planner.confirmClose():
            self.destroy()

    # -- link
    def set_conn(self, text, kind):
        col = {"ok": C.success, "wait": C.warning, "bad": C.danger}[kind]
        self.lblConn.configure(text=text, fg=col)
        lt.paint_dot(self.dotConn, col)

    def connect(self):
        if self.retry_job is not None:
            self.after_cancel(self.retry_job)
            self.retry_job = None
        self.last_odom = 0
        self.last_line = None
        if getattr(self, "_opening", None) is not None:
            return                      # one is already being opened in the background
        if self.link:
            self._close_in_background(self.link)
            self.link = None
        if self.tuner_proc and self.tuner_proc.poll() is None:
            self.set_conn("Lift tuner window has the USB port", "wait")
            return
        if self.demo:
            self.link = FakeRobot()
            self.set_conn("Demo robot", "ok")
            return
        try:
            import serial  # noqa: F401
        except ImportError:
            self.set_conn("pyserial missing", "bad")
            self.lblNote.configure(text="Install it with:  pip install pyserial", fg=C.danger)
            return
        if self.port:
            self.cands = [self.port]
        else:
            self.cands = lt.find_brain_ports()
        self.cand_idx = getattr(self, "cand_idx", 0) % max(1, len(self.cands))
        port = self.cands[self.cand_idx] if self.cands else None
        if not port:
            self.set_conn("No brain found", "bad")
            self.lblNote.configure(text="Plug in the brain over USB and close pros terminal / the lift tuner. Retrying…", fg=C.danger)
            self._schedule_retry()
            return
        controller = is_controller_port(port)
        vexcom = find_vexcom() if controller else None
        if controller and not vexcom:
            self.set_conn("Controller found, vexcom missing", "bad")
            self.lblNote.configure(text="The controller's radio needs vexcom.exe (installed with the PROS VS Code extension).", fg=C.danger)
            self._schedule_retry(3000)
            return
        # Opening takes seconds through the controller (vexcom is run, and waited for, more than
        # once): it happens on its own thread, so the windows can still be used meanwhile.
        result = {}

        def open_it():
            try:
                if getattr(self, "_closing", None) is not None:
                    self._closing.join()        # the old link lets go of the port first
                result["link"] = (VexcomLink(port, vexcom, self.debug, keep=("RUI|", "HEALTH|"))
                                  if vexcom else Link(port, self.debug))
            except Exception as e:  # noqa: BLE001
                result["error"] = e

        self._opening = (threading.Thread(target=open_it, daemon=True), result, port)
        self._opening[0].start()
        self.set_conn(f"Connecting on {port}…", "wait")

    def _close_in_background(self, link, discard=False):
        """Closing a controller link runs vexcom too: off the window's thread as well."""
        def close_it():
            try:
                link.close(discard_pending=True) if discard and isinstance(link, VexcomLink) else link.close()
            except Exception:  # noqa: BLE001
                pass
        self._closing = threading.Thread(target=close_it, daemon=True)
        self._closing.start()

    def _check_opening(self):
        """The background open has finished: take the link, or say why not and try again."""
        thread, result, port = self._opening
        if thread.is_alive():
            return
        self._opening = None
        if "error" in result:
            self.set_conn(f"Can't open {port}", "bad")
            self.lblNote.configure(text=f"{result['error']}  (is another program using the port?)", fg=C.danger)
            self._schedule_retry()
            return
        if self.link is not None or (self.tuner_proc and self.tuner_proc.poll() is None):
            self._close_in_background(result["link"])   # no longer wanted
            return
        self.link = result["link"]
        self.last_rui = 0.0
        self.got_line, self.connected_at = False, time.monotonic()
        self.set_conn(f"Waiting for robot on {port}", "wait")

    def _schedule_retry(self, delay=2000):
        if self.retry_job is None:
            self.retry_job = self.after(delay, self._retry)

    def _retry(self):
        self.retry_job = None
        if self.link is None and getattr(self, "_opening", None) is None \
                and not (self.tuner_proc and self.tuner_proc.poll() is None):
            self.connect()

    def _lost_link(self):
        old, self.link = self.link, None
        if self.planner is not None:
            self.planner.connectionLost()
        self._close_in_background(old, discard=True)
        self.set_conn("Connection lost — reconnecting", "wait")
        self._schedule_retry()

    def send(self, line):
        if not self.link:
            self.set_conn("Not connected", "bad")
            return
        self.link.send([line])

    def tap(self, x, y):
        if self.screen == "MOTORS" and self.motor_window:
            self.motor_window.deiconify()
            self.motor_window.lift()
            return
        self.send(f"TOUCH {x} {y}")

    # -- the DISTANCE page's offsets --
    def _key(self, e):
        """While the DISTANCE page's number pad is open, the keyboard types on it: digits, - or +, Backspace,
        Enter = OK, Escape = CANCEL. Each key becomes a tap on that key of the pad."""
        if self.screen != "DISTANCE" or not isinstance(self.data, dict) or self.data.get("pad") is None:
            return None
        if e.char and e.char in "0123456789":
            rect = pad_key_rect(D_PAD_LABELS.index(e.char))
        elif e.char in ("-", "+"):
            rect = pad_key_rect(5)
        elif e.keysym == "BackSpace":
            rect = pad_key_rect(11)
        elif e.keysym in ("Return", "KP_Enter"):
            rect = D_PAD_OK
        elif e.keysym == "Escape":
            rect = D_PAD_CANCEL
        else:
            return None
        self.tap((rect[0] + rect[2]) // 2, (rect[1] + rect[3]) // 2)
        return "break"

    def show_note(self, text, color, seconds=8.0):
        self.lblNote.configure(text=text, fg=color)
        self.note_until = time.monotonic() + seconds

    def save_distance_offsets(self):
        """Writes the brain's offsets (as the DISTANCE page shows them now) into include/distance_diag.hpp."""
        if self.screen != "DISTANCE" or not isinstance(self.data, dict):
            return
        cards = self.data["cards"]
        listing = "\n".join(f"    {c['name']}: {c['offset']:+d} mm" for c in cards)
        path = os.path.normpath(DISTANCE_HPP)
        if self.demo:
            self.show_note("Demo robot: nothing written. With the robot it would write:  "
                           + ", ".join(f"{c['name']} {c['offset']:+d}" for c in cards), C.warning)
            return
        if not messagebox.askyesno("Save offsets to code",
                                   f"Write these offsets into DISTANCE_DEFAULT_OFFSETS_MM in\n{path}?\n\n{listing}\n\n"
                                   "Build and upload the program afterwards: the code's offsets then replace "
                                   "what the brain's SD card holds.", parent=self):
            return
        try:
            old, new = write_distance_offsets([c["offset"] for c in cards])
        except (OSError, ValueError) as e:
            messagebox.showerror("Save offsets to code", str(e), parent=self)
            return
        self.show_note(f"Saved: DISTANCE_DEFAULT_OFFSETS_MM = {{{', '.join(new)}}} (was {{{', '.join(old)}}}) in "
                       "include/distance_diag.hpp. Build and upload to use it.", C.success, 15.0)

    def open_tuner(self):
        if self.link:
            self._close_in_background(self.link)
            self.link = None
        if getattr(self, "_closing", None) is not None:
            self._closing.join(timeout=20)      # the tuner needs the port free
        args = [sys.executable, os.path.join(HERE, "lift_tuner.py")] + (["--demo"] if self.demo else [])
        self.tuner_proc = subprocess.Popen(args)
        self.set_conn("Lift tuner window has the USB port", "wait")
        self.lblNote.configure(text="Close the lift tuner window to get this one back.", fg=C.muted)

    # -- incoming
    def _not_silence(self, began):
        """The window was busy from `began` (drawing, planning, writing a report): lines could not
        be read, so that time is not the robot being silent."""
        now = time.monotonic()
        if now - began > BUSY_S:
            if self.last_rui:
                self.last_rui = now
            self.connected_at = now

    def poll(self):
        last = getattr(self, "_polled_at", None)
        if last is not None:
            self._not_silence(last)             # busy since the last look
        began = time.monotonic()
        if getattr(self, "_opening", None) is not None:
            self._check_opening()
        if self.tuner_proc and self.tuner_proc.poll() is not None:
            self.tuner_proc = None
            self.connect()
        if self.link:
            if getattr(self.link, "tick", None):
                self.link.tick()
            if self.link.dead:
                err = getattr(self.link, "error", None)
                self._lost_link()
                if err:
                    self.lblNote.configure(text=err, fg=C.danger)
            else:
                try:
                    while True:
                        self.on_line(self.link.lines.get_nowait())
                except queue.Empty:
                    pass
                self._pump_pid_lines()
                self._not_silence(began)        # busy just now, working through what arrived
                if (not self.demo and self.link and not getattr(self, "got_line", True)
                        and time.monotonic() - self.connected_at > 3):
                    # The port opened, but not one line has come back: the brain is not talking on it.
                    if len(getattr(self, "cands", [])) > 1:
                        # The brain has two USB ports and only one carries the program's text: try the other.
                        self.cand_idx = (self.cand_idx + 1) % len(self.cands)
                        self._lost_link()
                        self.lblNote.configure(text="No robot updates on this port. Trying the next available port.", fg=C.danger)
                        return self.after(40, self.poll)
                    self.set_conn("Port open, but the brain is silent", "wait")
                    self.lblNote.configure(text="Is the brain running this program (not just powered on)? Is the new code uploaded? "
                                                "Is VEXNET field control on? Retrying every 3 s.", fg=C.danger)
                    self.connected_at = time.monotonic()
                    if self.planner is not None and self.screen == "PLANNER":
                        self._lost_link()
                if not self.demo and self.link and self.last_rui and time.monotonic() - self.last_rui > SILENCE_LIMIT_S:
                    if self.planner is not None and self.screen == "PLANNER":
                        self._lost_link()
                        return self.after(40, self.poll)
                    self.set_conn("Connected, but the menu is not open", "wait")
                    self.lblNote.configure(text="Hold DPAD-LEFT on the controller as driver control starts.", fg=C.muted)
                    self.last_rui = 0.0
        if self.screen == "ODOM":
            now = time.monotonic()
            live = self.link is not None and now - self.last_odom < 1.0
            if live and self.data["token"] and self.data["compatible"] and now - self.last_odom_ping >= 0.35:
                self.send(f"OC {self.data['token']} PING")
                self.last_odom_ping = now
            if live != self.odom_online:
                self.odom_online = live
                self.calibration.update_state(self.data, live)
        if self.motor_window and (not self.link or time.monotonic() - self.motor_seen > 2.5):
            self.motor_window.map.delete("all")
            self.motor_window.summary.configure(text="Waiting for fresh motor readings")
        if self.screen == "PLANNER" and self.data["sample"] and self.data["health"] != "SSS":
            if not self.link or time.monotonic() - self.health_seen > 3:
                self.data["health"] = "SSS"
                self.mirror.show("PLANNER", self.data)
                if self.planner:
                    self.planner.showOdomHealth("SSS")
        if self.planner:
            self.planner.robotHealth.check_freshness(self.link is not None)
        self._polled_at = time.monotonic()
        self.after(40, self.poll)

    def on_line(self, line):
        if line.startswith("HEALTH|"):
            sample = robot_health.parse_sample(line)
            if sample:
                self.got_line = True
                if sample.mode == "A" and self.planner is None:
                    self._open_planner()
                    if self.planner:
                        self.planner._showTab(3)
                if self.planner:
                    self.planner.robotHealth.receive(sample)
            return
        parsed = parse_rui(line)
        if not parsed:
            return
        self.last_rui = time.monotonic()
        self.got_line = True
        screen, data = parsed
        if screen == "PLANNER" and data["sample"]:
            stamp, codes = data["sample"]
            if stamp != self.health_stamp:
                self.health_stamp, self.health_seen = stamp, self.last_rui
            data["health"] = codes if self.last_rui - self.health_seen <= 3 else "SSS"
        else:
            self.health_stamp = None
            if screen == "PLANNER":
                data["health"] = "UUU"
        self._to_planner(parsed)
        self._to_pid_tuner(parsed)
        if self.link:
            self.set_conn(f"Connected to {getattr(self.link, 'port', 'brain')}" if not self.demo else "Demo robot", "ok")
        screen, data = parsed
        if screen == "MOTORS":
            if self.motor_window is None:
                self.motor_window = MotorWindow(self)
            self.motor_seen = time.monotonic()
            self.motor_window.render(data)
        elif self.motor_window:
            self.motor_window.destroy()
            self.motor_window = None
        if screen == "ODOM" and line != self.last_line:
            self.last_odom = time.monotonic()
            if data["token"] and data["compatible"] and (self.screen != "ODOM" or self.data["token"] != data["token"]):
                self.send(f"OC {data['token']} PING")
                self.last_odom_ping = self.last_odom
            self.odom_online = True
            self.calibration.update_state(data, True)
        if line == self.last_line:
            return
        self.last_line = line
        old_screen = self.screen
        self.screen, self.data = parsed
        if screen == "ODOM":
            if old_screen != screen:
                self.mirror.pack_forget()
                self.calibration.pack(fill="both", expand=True, after=self.actions)
        else:
            if old_screen == "ODOM":
                self.calibration.pack_forget()
                self.mirror.pack(after=self.actions)
            self.mirror.show(screen, data)
        if old_screen != screen or screen != "ODOM":
            self.update_actions()

    # -- the PID tuner window (tools/pid_tuner.py, debi's) --
    def _to_pid_tuner(self, parsed):
        screen, data = parsed
        if screen == "PID_TUNER" and self.pid_tuner is None:
            try:
                from pid_tuner import PidTunerWindow
            except Exception as e:  # noqa: BLE001
                self.lblNote.configure(text=f"pid_tuner.py failed to load: {e}", fg=C.danger)
                return
            self.pid_tuner = PidTunerWindow(self, PlannerLink(self))
            self.pid_tuner.onReconnect = self.connect
            self.pid_tuner.bind("<Destroy>", lambda e: setattr(self, "pid_tuner", None) if e.widget is self.pid_tuner else None)
        if self.pid_tuner is None:
            return
        if screen == "PID_TUNER":
            if self.pid_tuner.state() == "withdrawn":
                self.pid_tuner.deiconify()
            state = data
        else:   # the brain is somewhere else: the window says so and keeps its graph
            state = {"screen": screen, "pid": None, "result": None}
        try:
            self.pid_tuner.applyState(state)
        except Exception as e:  # noqa: BLE001
            self.lblNote.configure(text=f"PID tuner window: {e}", fg=C.danger)

    def _pump_pid_lines(self):
        lines = getattr(self.link, "pid_lines", None)
        if lines is None:
            return
        try:
            while True:
                line = lines.get_nowait()
                if line.startswith("LOG|"):             # the robot's recording of a run (run_log.cpp)
                    if self.last_rui:                   # still talking: not a lost link
                        self.last_rui = time.monotonic()
                    if self.planner is not None:
                        self.planner.feedLogLine(line)
                    else:
                        self._log_backlog.append(line)
                        del self._log_backlog[:-1500]
                elif self.pid_tuner is not None:
                    self.pid_tuner.feedLine(line)
        except queue.Empty:
            pass

    # -- the map planner (tools/path_planner.py, debi's) --
    def _open_planner(self):
        try:
            from path_planner import PlannerWindow
        except Exception as e:  # noqa: BLE001
            self.lblNote.configure(text=f"path_planner.py failed to load: {e}", fg=C.danger)
            return
        self.planner = PlannerWindow(self, PlannerLink(self))
        self.planner.onReconnect = self.connect
        self.planner.bind("<Destroy>", lambda e: setattr(self, "planner", None) if e.widget is self.planner else None)
        for line in self._log_backlog:
            self.planner.feedLogLine(line)
        self._log_backlog = []

    def _to_planner(self, parsed):
        screen, data = parsed
        if screen == "PLANNER" and self.planner is None:
            self._open_planner()
        if self.planner is None:
            return
        if screen == "PLANNER":
            if self.planner.state() == "withdrawn":
                self.planner.deiconify()
            state = {"screen": "PLANNER", "health": data["health"],
                     "plot": {"poseX": data["x"], "poseY": data["y"], "poseTheta": data["theta"]},
                     "path": data["path"], "plan": (PLAN_STATES[data["status"]], data["block"], data["count"])}
        else:   # the brain is somewhere else: the planner says so and keeps what it has
            state = {"screen": screen, "plot": None, "path": [], "plan": None}
        try:
            self.planner.applyState(state)
        except Exception as e:  # noqa: BLE001
            self.lblNote.configure(text=f"planner window: {e}", fg=C.danger)

    def update_actions(self):
        labels = {"MOTORS": "Motor monitor", "HOME": "Driver menu", "TEMPS": "Motor temps", "TEST_CONFIRM": "Motor test", "TEST_RUN": "Motor test",
                  "TOOL": TOOL_NAMES.get(self.data, "") + " is open on the brain" if self.screen == "TOOL" else "",
                  "DISTANCE": "Distance sensor", "IMU": "IMU calibration", "PID_TUNER": "PID tuner (the window opens on the laptop)", "PLANNER": "Map path planner (the window opens on the laptop)",
                  "DRIVE": "The robot is driving"}
        self.lblScreen.configure(text=labels.get(self.screen, ""))
        self.btnLeave.pack_forget()
        self.btnTuner.pack_forget()
        self.btnSaveOffsets.pack_forget()
        if self.screen in ("TOOL", "DISTANCE", "PLANNER", "PID_TUNER", "ODOM", "MOTORS", "IMU"):
            self.btnLeave.pack(side="right")
            if self.data in ("LIFT", "INTAKE"):
                self.btnTuner.pack(side="right", padx=(0, lt.S(8)))
            if self.screen == "DISTANCE":
                self.btnSaveOffsets.pack(side="right", padx=(0, lt.S(8)))
        if time.monotonic() < self.note_until:
            return   # a note (e.g. "Saved ...") is still showing
        if self.screen == "ODOM":
            note = "Calibration saves to src/main.cpp. Controller B also stops a trial."
        elif self.screen == "DISTANCE":
            note = "Click the picture like the brain's touchscreen. With the number pad open, you can also type."
        else:
            note = "Click the picture like the brain's touchscreen."
        self.lblNote.configure(text=note, fg=C.muted)


def main():
    ap = argparse.ArgumentParser(description="The V5 brain's driver menu on the laptop.")
    ap.add_argument("--demo", action="store_true", help="a pretend brain, no robot needed")
    ap.add_argument("--debug", action="store_true", help="print every line to / from the robot")
    ap.add_argument("--port", help="serial port of the brain (default: look for it)")
    args = ap.parse_args()
    lt.enable_hidpi()
    App(args.demo, args.debug, args.port).mainloop()


if __name__ == "__main__":
    main()

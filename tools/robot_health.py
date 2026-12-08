"""Robot Health tab and decoder for the brain's independent HEALTH stream."""
import re
import time
import tkinter as tk
from dataclasses import dataclass

from odometry_health import SENSORS, STATES

GROUPS = ("Left drive", "Right drive", "Lift motor", "Intake motor", "Claw arm motor")
COLORS = {"fault": "#ff8d93", "warning": "#ffcf79", "ok": "#68dfac", "info": "#a5b1c2"}
MOTORS = {
    "X": ("fault", "No motor response"), "H": ("fault", "Over temperature"),
    "R": ("warning", "Powered, near zero RPM"), "S": ("warning", "Below expected speed"),
    "L": ("warning", "At current limit"), "G": ("ok", "Turning"),
    "I": ("ok", "Idle"), "C": ("ok", "Coasting"), "A": ("ok", "Starting"),
}
DISTANCE = {
    "G": ("ok", "Target detected"), "O": ("ok", "No target in range"),
    "F": ("fault", "Sensor missing"), "X": ("fault", "No ESP32 link"),
    "B": ("fault", "Invalid ESP32 frames"), "S": ("fault", "Distance data stale"),
}
# Named as the brain's DISTANCE page names them (SENSOR 1 to 3), with the chip they are.
DISTANCE_SENSORS = ("SENSOR 1 · VL53L0X", "SENSOR 2 · VL53L0X", "SENSOR 3 · VL53L0X")
WARM_C, HOT_C = 45, 55  # the brain's thermal dashboard bands: V5 motors cut their own power at 55 C


@dataclass(frozen=True)
class Sample:
    stamp: int
    mode: str
    odom: str
    distance: str
    battery: int
    mechanisms: str
    motors: tuple
    distances: str = ""   # one code per distance sensor (see DISTANCE); "" from older firmware
    temps: tuple = ()     # degrees C per motor, in `motors` order; -1 = no answer


def parse_sample(line):
    payload, _, checksum = line.rstrip("\r\n").rpartition("|*")
    if not re.fullmatch(r"[0-9A-F]{2}", checksum) or sum(map(ord, payload)) % 256 != int(checksum, 16):
        return None
    fields = payload.split("|")
    if len(fields) not in (8, 10) or fields[0] != "HEALTH":
        return None
    _, stamp, mode, odom, distance, battery, mechanisms, groups, *extra = fields
    if not (re.fullmatch(r"[0-9]{1,10}", stamp) and mode in ("A", "P")
            and re.fullmatch(r"[GCF][GF]{3}", odom) and distance in DISTANCE
            and re.fullmatch(r"-1|[0-9]{1,3}", battery) and int(battery) <= 100
            and re.fullmatch(r"[01X][01]{3}", mechanisms)):
        return None
    groups = groups.split("#")
    if len(groups) != len(GROUPS):
        return None
    motors, ports = [], set()
    for name, group in zip(GROUPS, groups):
        for item in group.split(";"):
            match = re.fullmatch(r"([1-9][0-9]?)([A-Z])", item)
            if not match:
                return None
            port, code = int(match[1]), match[2]
            if port > 21 or port in ports or code not in MOTORS:
                return None
            ports.add(port)
            motors.append((name, port, code))
    distances, temps = "", ()
    if extra:
        distances, temp_text = extra
        found = [item for group in temp_text.split("#") for item in group.split(";")]
        if (not re.fullmatch(r"[GOFSBX]{3}", distances) or len(found) != len(motors)
                or not all(re.fullmatch(r"-1|[0-9]{1,3}", item) for item in found)):
            return None
        temps = tuple(int(item) for item in found)
    return Sample(int(stamp), mode, odom, distance, int(battery), mechanisms, tuple(motors), distances, temps)


def component_rows(sample, stale, legacy_odom, pin_enabled):
    missing = ("info", "Stale" if stale else "No data")
    live = sample if not stale else None
    rows = []
    for name, code in zip(SENSORS, live.odom[:3] if live else legacy_odom):
        level = {"G": "ok", "C": "warning", "F": "fault"}.get(code, "info")
        rows.append((name, level, STATES[code][0]))
    def add(name, reading):
        rows.append((name, *(reading if live else missing)))

    add("Odometry pose", ("ok", "Valid") if live and live.odom[3] == "G" else ("fault", "Invalid pose"))
    if live and live.distances:
        readings = [DISTANCE[code] for code in live.distances]
        names = DISTANCE_SENSORS
    else:
        readings = [DISTANCE[live.distance] if live else missing]
        names = ("Claw distance · VL53L0X",)
    for name, reading in zip(names, readings):
        if pin_enabled or (live and live.mode == "A"):
            add(name, reading)
        else:
            rows.append((name, "info", "Disabled in planner"))
    pct = live.battery if live else -1
    add("Brain battery", ("fault", "Read error") if pct < 0 else
        ("warning" if pct <= 25 else "ok", f"{pct}% charge"))
    limit, homed, orient, claw = live.mechanisms if live else "X000"
    add("Lift limit switch · ADI D", ("fault", "Read error") if limit == "X" else
        ("info", "Pressed" if limit == "1" else "Released"))
    add("Lift encoder zero", ("ok", "Homed") if homed == "1" else ("warning", "Lift needs homing"))
    for name, value in (("Lift orientation · ADI A", orient), ("Claw piston · ADI B", claw)):
        add(name, ("info", "Extend command" if value == "1" else "Retract command"))
    if sample:
        temps = sample.temps or (None,) * len(sample.motors)
        for (name, port, code), temp in zip(sample.motors, temps):
            level, text = MOTORS[code]
            if temp is not None and temp >= 0 and code != "X":
                if level == "ok" and temp >= WARM_C:
                    level = "warning"
                text = f"{text} · {temp}°C"
            add(f"{name} · port {port}", (level, text))
    else:
        rows.extend((name, *missing) for name in GROUPS)
    return sorted(rows, key=lambda row: {"fault": 0, "warning": 1}.get(row[1], 2))


class RobotHealthPanel(tk.Frame):
    def __init__(self, parent, bg, foreground, set_tab_label):
        super().__init__(parent, bg=bg)
        self.sample = None
        self.stale = False
        self.seen = 0.0
        self.legacy_odom = "UUU"
        self.pin_enabled = True
        self.last_rows = None
        self.labels = []
        self.plan = ("IDLE", -1, 0)
        self.set_tab_label = set_tab_label
        self.columnconfigure(0, weight=1)
        self.summary = tk.Label(self, bg=bg, anchor="w", font=("Segoe UI", 13, "bold"))
        self.summary.grid(row=0, columnspan=2, sticky="ew", pady=(4, 2))
        self.context = tk.Label(self, bg=bg, fg=foreground, anchor="w", font=("Segoe UI", 9))
        self.context.grid(row=1, columnspan=2, sticky="ew", pady=(0, 8))
        self.refresh()

    def receive(self, sample):
        if self.sample and self.sample.stamp == sample.stamp:
            return
        self.sample = sample
        self.seen = time.monotonic()
        self.stale = False
        self.refresh()

    def check_freshness(self, connected):
        if self.sample and not self.stale and (not connected or time.monotonic() - self.seen > 3):
            self.stale = True
            self.refresh()

    def refresh(self):
        rows = component_rows(self.sample, self.stale, self.legacy_odom, self.pin_enabled)
        faults = sum(level == "fault" for _, level, _ in rows)
        warnings = sum(level == "warning" for _, level, _ in rows)
        issues = [f"{n} {label}{'s' if n != 1 else ''}" for n, label in
                  ((faults, "fault"), (warnings, "warning")) if n]
        if self.stale:
            title, subtitle = "Health readings are stale", "Waiting for a fresh robot sample"
        elif self.sample:
            title = " · ".join(issues) or "No faults reported"
            subtitle = "Autonomous period" if self.sample.mode == "A" else "Planner telemetry"
            status, step, count = self.plan
            if self.sample.mode == "P" and status == "RUNNING":
                subtitle = "Running autonomous" + (f" · step {step + 1} of {count}" if 0 <= step < count else "")
        else:
            title = " · ".join(issues) or "Waiting for robot health"
            subtitle = ("Only odometry readings received" if self.legacy_odom != "UUU"
                        else "Connect to the brain for live readings")
        color = COLORS["fault" if faults else "warning" if warnings or self.stale else
                       "ok" if self.sample else "info"]
        signature = (rows, title, subtitle, color)
        if signature == self.last_rows:
            return
        self.last_rows = signature
        count = faults + warnings
        self.set_tab_label(f"Robot Health ({count})" if count and not self.stale else "Robot Health")
        self.summary.configure(text=title, fg=color)
        self.context.configure(text=subtitle)
        while len(self.labels) < len(rows):
            n = len(self.labels)
            pair = [tk.Label(self, bg=self["bg"], anchor=anchor, font=("Segoe UI", 9))
                    for anchor in ("w", "e")]
            for column, label in enumerate(pair):
                label.grid(row=n + 2, column=column, sticky="ew", pady=2)
            self.labels.append(pair)
        while len(self.labels) > len(rows):
            for label in self.labels.pop():
                label.destroy()
        for (name, level, value), (label, reading) in zip(rows, self.labels):
            label.configure(text=name, fg=self.context["fg"])
            prefix = {"fault": "Fault · ", "warning": "Warning · "}.get(level, "")
            reading.configure(text=prefix + value, fg=COLORS[level])

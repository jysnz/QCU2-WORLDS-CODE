"""Laptop controls for the Driver Menu's Odometry Setup screen."""

import math
import re
import tempfile
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import lift_tuner as lt

C = lt.C
IDLE, DRIVING, PUSHING, SETTLING, MEASURE = range(5)
RESULT_FIELDS = ("current", "previous", "count", "combined", "actual", "odom", "degrees",
                 "original", "effective", "factor", "error", "verify_error", "tolerance", "verification", "revision")
SOURCE = Path(__file__).resolve().parent.parent / "src" / "main.cpp"


def parse_odometry(raw):
    parts = raw.split("|")
    compatible = len(parts) == 5
    if compatible:
        telemetry, status, blocker, vertical, horizontal = parts
    else:
        telemetry, status, vertical, horizontal = parts
        blocker = "Upload the updated firmware to enable calibration and save to source."
        vertical += ",0"
        horizontal += ",0"
    token, tick, phase, axis, ready, progress, v_deg, h_deg, v_in, h_in, heading = telemetry.split(",")
    return {
        "token": int(token), "tick": int(tick), "phase": int(phase), "axis": int(axis),
        "ready": compatible and ready == "1", "compatible": compatible,
        "progress": int(progress), "live": tuple(map(float, (v_deg, h_deg, v_in, h_in, heading))),
        "status": status, "blocker": blocker,
        "wheels": [dict(zip(RESULT_FIELDS, map(float, row.split(",")), strict=True))
                   for row in (vertical, horizontal)],
    }


def write_diameters(source, axis, current, previous):
    """Replace the selected wheel's two constants and preserve the rest of main.cpp."""
    if axis not in (0, 1) or not 0.25 <= current <= 12 or not (previous == 0 or 0.25 <= previous <= 12):
        raise ValueError("Invalid wheel diameter.")
    source = Path(source)
    with source.open(encoding="utf-8", newline="") as file:
        original = file.read()
    code = original
    wheel = ("VERTICAL", "HORIZONTAL")[axis] + "_WHEEL_DIAMETER"
    for name, value in ((wheel, current), ("PREVIOUS_" + wheel, previous)):
        declaration = rf"(?m)^([ \t]*constexpr[ \t]+float[ \t]+{name}[ \t]*=[ \t]*)[^;\r\n]+(;)"
        code, count = re.subn(declaration, lambda m: f"{m[1]}{value:.9f}f{m[2]}", code)
        if count != 1:
            raise ValueError(f"Expected one {name} constant in src/main.cpp.")

    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=source.parent, encoding="utf-8", newline="",
                                         prefix=".tracking-calibration-", delete=False) as file:
            temporary = Path(file.name)
            file.write(code)
        with source.open(encoding="utf-8", newline="") as file:
            if file.read() != original:
                raise ValueError("src/main.cpp changed while saving. Try again.")
        temporary.replace(source)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def reading(value, unit, digits):
    return f"{value:.{digits}f} {unit}" if math.isfinite(value) else "Unavailable"


class CalibrationPanel(tk.Frame):
    def __init__(self, parent, send):
        super().__init__(parent, bg=C.base)
        self.send = send
        self.data = None
        self.live = False
        self.axis = 0
        self.phase_key = None
        self.pending_save = None

        tk.Label(self, text="Odometry Setup", bg=C.base, fg=C.text,
                 font=lt.fnt(lt.T["title"], "bold")).pack(anchor="w")
        tabs = tk.Frame(self, bg=C.base)
        tabs.pack(fill="x")
        self.tabs = []
        for axis, label in enumerate(("Vertical wheel", "Horizontal wheel")):
            tab = lt.Btn(tabs, label, lambda i=axis: self.select(i), compact=True)
            tab.pack(side="left")
            self.tabs.append(tab)
        self.stop = lt.Btn(tabs, "Emergency Stop", lambda: self.send_command("STOP"), variant="danger", compact=True)
        self.stop.pack(side="right")

        controls = tk.Frame(self, bg=C.base)
        controls.pack(side="bottom", fill="x", pady=(lt.S(8), 0))
        buttons = tk.Frame(controls, bg=C.base)
        buttons.pack(fill="x")
        self.apply = lt.Btn(buttons, "Apply and Save Calibration", lambda: self.save("APPLY"), variant="primary")
        self.reset = lt.Btn(buttons, "Reset to Previous Values", lambda: self.save("RESET"))
        self.apply.pack(side="left")
        self.reset.pack(side="left", padx=lt.S(6))
        self.save_note = lt.Note(controls)

        self.page = lt.ScrollPage(self)
        self.page.canvas.configure(width=lt.S(460), height=lt.S(325))
        self.page.pack(fill="both", expand=True)
        self.bind_all("<MouseWheel>", self.scroll, add="+")

        telemetry = tk.Frame(self.page.body, bg=C.panel, padx=lt.S(12), pady=lt.S(6))
        telemetry.pack(fill="x", pady=lt.S(6))
        self.readouts = []
        for i, caption in enumerate(("Vertical sensor", "Horizontal sensor", "IMU heading",
                                     "Forward odometry", "Sideways odometry")):
            row, col = divmod(i, 3)
            telemetry.columnconfigure(col, weight=1)
            cell = tk.Frame(telemetry, bg=C.panel)
            cell.grid(row=row, column=col, sticky="w", padx=(0, lt.S(12)))
            tk.Label(cell, text=caption, bg=C.panel, fg=C.muted, font=lt.fnt()).pack(anchor="w")
            label = tk.Label(cell, bg=C.panel, fg=C.text, font=lt.mono())
            label.pack(anchor="w")
            self.readouts.append(label)

        section = tk.Frame(self.page.body, bg=C.panel, padx=lt.S(12), pady=lt.S(8))
        section.pack(fill="x", pady=(0, lt.S(6)))
        self.heading = tk.Label(section, bg=C.panel, fg=C.text, font=lt.fnt(lt.T["body"], "bold"))
        self.heading.pack(anchor="w")
        self.instructions = lt.Note(section)
        self.instructions.pack(fill="x", pady=(0, lt.S(6)))
        row = tk.Frame(section, bg=C.panel)
        row.pack(fill="x")
        self.start = lt.Btn(row, "", lambda: self.send_command("START"), variant="primary")
        self.start.pack(side="left")
        self.end = lt.Btn(row, "End Calibration", lambda: self.send_command("END"))
        self.end.pack(side="left", padx=lt.S(4))
        self.tolerance = tk.StringVar(value="0.1")
        self.tolerance_field = self.field(section, "Tolerance", self.tolerance,
                                         "Verify Calibration", lambda: self.enter("VERIFY", self.tolerance, 0.001, 24))
        self.actual = tk.StringVar()
        self.actual_field = self.field(section, "Tape measurement", self.actual,
                                     "Record Measurement", lambda: self.enter("MEASURE", self.actual, 1, 120))
        ttk.Style(self).configure("Calibration.Horizontal.TProgressbar", troughcolor=C.sunken,
                                  bordercolor=C.line, background=C.accent, lightcolor=C.accent,
                                  darkcolor=C.accent, thickness=lt.S(6))
        self.progress = ttk.Progressbar(section, maximum=100, style="Calibration.Horizontal.TProgressbar")
        self.progress.pack(fill="x", pady=(lt.S(8), lt.S(4)))
        self.status = lt.Note(section)
        self.status.pack(fill="x")
        self.error = lt.Note(section, fg=C.danger)

        results = tk.Frame(self.page.body, bg=C.panel, padx=lt.S(12), pady=lt.S(8))
        results.pack(fill="x")
        results.columnconfigure(1, weight=1)
        results.columnconfigure(3, weight=1)
        self.values = {}
        self.metric_rows = []
        metrics = (("Target distance", "target"), ("Actual physical distance", "actual"),
                   ("Odometry-measured distance", "odom"), ("Sensor displacement", "degrees"),
                   ("Original wheel diameter", "original"), ("Calibrated wheel diameter", "effective"),
                   ("Percentage error", "error"), ("Correction factor", "factor"),
                   ("Active wheel diameter", "current"), ("Combined diameter", "combined"))
        for label, key in metrics:
            caption = tk.Label(results, text=label, bg=C.panel, fg=C.muted, font=lt.fnt())
            value = tk.Label(results, bg=C.panel, fg=C.text, font=lt.mono())
            self.metric_rows.append((caption, value))
            self.values[key] = value
        self.verdict = lt.Note(results)
        results.bind("<Configure>", self.layout_results)

    def layout_results(self, event):
        columns = 2 if event.width >= lt.S(455) else 1
        for i, (caption, value) in enumerate(self.metric_rows):
            row, col = divmod(i, columns)
            caption.grid(row=row, column=2 * col, sticky="w", padx=(0, lt.S(8)))
            value.grid(row=row, column=2 * col + 1, sticky="w", padx=(0, lt.S(4)))
        self.verdict.grid(row=len(self.metric_rows) // columns, column=0, columnspan=4,
                          sticky="ew", pady=(lt.S(4), 0))
        self.after_idle(self.page.refit_if_stale)

    def scroll(self, event):
        if self.winfo_ismapped() and str(event.widget).startswith(str(self.page)):
            self.page.canvas.yview_scroll(-int(event.delta / 120), "units")

    @staticmethod
    def field(parent, label, variable, action, command):
        row = tk.Frame(parent, bg=C.panel)
        row.pack(fill="x", pady=(lt.S(5), 0))
        tk.Label(row, text=label, bg=C.panel, fg=C.text, font=lt.fnt()).pack(side="left")
        field = lt.Field(row, variable, unit="in")
        field.pack(side="left", padx=lt.S(8))
        field.entry.bind("<Return>", lambda _event: command() if str(field.entry["state"]) == "normal" else None)
        button = lt.Btn(row, action, command)
        button.pack(side="left")
        return field, button, row

    def send_command(self, command, value=0):
        if self.live or (command == "STOP" and self.data):
            self.error.pack_forget()
            self.send(f"OC {self.data['token']} {command} {self.axis} {value}")

    def set_save_note(self, message, color):
        self.save_note.configure(text=message, fg=color)
        self.save_note.pack(fill="x", pady=(lt.S(4), 0))

    def save(self, command):
        if not self.live or not self.data["ready"] or self.data["phase"] != IDLE or self.pending_save:
            return
        wheel = self.data["wheels"][self.axis]
        if command == "APPLY":
            diameter, previous = wheel["combined"], wheel["current"]
        else:
            diameter, previous = wheel["previous"], 0
        try:
            write_diameters(SOURCE, self.axis, diameter, previous)
        except (OSError, UnicodeError, ValueError) as exc:
            self.set_save_note(f"Could not write src/main.cpp. {exc}", C.danger)
            return

        ticket = (self.axis, wheel["revision"], diameter)
        self.pending_save = ticket
        self.set_save_note("Saved to src/main.cpp. Waiting for the robot to confirm the live update.", C.muted)
        self.send_command(command, f"{diameter:.9f}")
        self.update_state(self.data, self.live)
        self.after(2500, lambda: self.save_timeout(ticket))

    def save_timeout(self, ticket):
        if self.pending_save is not ticket:
            return
        self.pending_save = None
        self.set_save_note("Saved to src/main.cpp. Live update unconfirmed. Rebuild and upload to use the saved value.",
                           C.warning)
        self.update_state(self.data, self.live)

    def enter(self, command, variable, low, high):
        try:
            value = float(variable.get())
        except ValueError:
            value = math.nan
        if low <= value <= high:
            self.send_command(command, value)
        else:
            self.error.configure(text=f"Enter a distance from {low:g} to {high:g} inches.")
            self.error.pack(fill="x")

    def select(self, axis):
        self.axis = axis
        self.error.pack_forget()
        self.update_state(self.data, self.live)

    def update_state(self, data, live):
        self.data, self.live = data, live
        if self.pending_save and live:
            axis, revision, diameter = self.pending_save
            wheel = data["wheels"][axis]
            if wheel["revision"] > revision and math.isclose(wheel["current"], diameter, rel_tol=0, abs_tol=1e-9):
                self.pending_save = None
                self.set_save_note("Applied live and saved to src/main.cpp. Rebuild and upload to keep it after a restart.",
                                   C.success)
        phase, active = data["phase"], data["axis"]
        if phase != IDLE:
            self.axis = active
        horizontal = self.axis == 1
        key = (data["token"], phase, active)
        if key != self.phase_key:
            self.error.pack_forget()
            if phase == MEASURE:
                self.actual.set("24" if horizontal else "")
                self.page.canvas.yview_moveto(0)
            self.phase_key = key

        readings = (data["live"][0], data["live"][1], data["live"][4], data["live"][2], data["live"][3])
        for label, value, unit in zip(self.readouts, readings, ("°", "°", "°", "in", "in")):
            label.configure(text=reading(value, unit, 2) if live else "—")
        self.heading.configure(text=f"{'Horizontal' if horizontal else 'Vertical'} Tracking Wheel Calibration")
        self.instructions.configure(text=("Push sideways exactly 24 inches without rotating the chassis."
                                          if horizontal else "Clear the path. The robot will drive forward 24 inches."))
        self.start.configure(text="Start Calibration" if horizontal else "Drive 24 Inches")
        if horizontal:
            self.end.pack(side="left", padx=lt.S(4))
        else:
            self.end.pack_forget()
        idle = phase == IDLE
        ready = live and data["ready"] and self.pending_save is None
        wheel = data["wheels"][self.axis]
        for i, tab in enumerate(self.tabs):
            tab.configure(state="normal" if idle else "disabled",
                          variant="primary" if i == self.axis else "secondary")
        for button, enabled in ((self.start, idle and ready), (self.end, phase == PUSHING and ready),
                                (self.stop, data["token"] > 0), (self.apply, idle and ready and wheel["count"] > 0),
                                (self.reset, idle and ready and wheel["previous"] > 0)):
            state = "normal" if enabled else "disabled"
            if button._state != state:
                button.configure(state=state)
        for (field, button, row), shown in ((self.actual_field, phase == MEASURE), (self.tolerance_field, idle)):
            if shown:
                row.pack(fill="x", pady=(lt.S(5), 0), before=self.progress)
            else:
                row.pack_forget()
            state = "normal" if shown and ready else "disabled"
            if str(field.entry["state"]) != state:
                field.set_state(state)
                button.configure(state=state)

        self.status.configure(text=(data["blocker"] or data["status"]) if live else
                              "Connection lost. The brain stops an active trial on timeout.")
        self.progress.configure(value=data["progress"] if live else 0)
        units = {"actual": ("in", 3), "odom": ("in", 3), "degrees": ("°", 2),
                 "original": ("in", 4), "effective": ("in", 4), "current": ("in", 4),
                 "error": ("%", 2), "factor": ("×", 5)}
        self.values["target"].configure(text="24 in")
        for metric, (unit, digits) in units.items():
            valid = metric == "current" or wheel["actual"] > 0
            self.values[metric].configure(text=reading(wheel[metric], unit, digits) if valid else "—")
        count = int(wheel["count"])
        self.values["combined"].configure(text=f"{wheel['combined']:.4f} in ({count})" if count else "—")
        verification = wheel["verification"]
        if verification:
            self.verdict.configure(
                text=f"{'Pass' if verification == 1 else 'Fail'} · {wheel['verify_error']:+.3f} in remaining error "
                     f"(±{wheel['tolerance']:.3f} in tolerance)",
                fg=C.success if verification == 1 else C.danger)
        else:
            self.verdict.configure(text="", fg=C.muted)
        self.after_idle(self.page.refit_if_stale)

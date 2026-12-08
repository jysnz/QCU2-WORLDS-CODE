"""Open the path planner on its own, with no robot connected.

    python tools/path_planner_offline.py

Everything on the map works -- placing motions, the previews, swings, curves,
save / load / export. Only what needs the brain (Run, Send to robot, Drive)
does nothing, since the commands go nowhere.
"""
import importlib.util
import os
import subprocess
import sys
import tkinter as tk

HERE = os.path.dirname(os.path.abspath(__file__))
VENV_PYTHON = os.path.join(HERE, os.pardir, ".venv", "Scripts", "python.exe")

# Without Pillow the planner cannot resize the field: the map stays 500 px and is cut off in a
# smaller window. A plain "python" may be one that lacks it (MSYS2's), so use the project's own.
if (__name__ == "__main__" and importlib.util.find_spec("PIL") is None
        and os.path.exists(VENV_PYTHON)
        and os.path.normcase(sys.prefix) != os.path.normcase(
            os.path.abspath(os.path.join(HERE, os.pardir, ".venv")))):
    sys.exit(subprocess.call([VENV_PYTHON, os.path.abspath(__file__)] + sys.argv[1:]))

sys.path.insert(0, HERE)
import lift_tuner as lt  # noqa: E402  (display setup shared with remote_touch.py)
from path_planner import PlannerWindow  # noqa: E402


class OfflineLink:
    """Stands in for the serial link to the brain: every command is dropped."""

    def _send(self, *_args, **_kwargs):
        pass


def make_root():
    """A root set up the way remote_touch.py sets up its own, so the planner has
    the same fonts and sizes with or without the robot."""
    lt.enable_hidpi()
    root = tk.Tk()
    lt.init_look(root)
    return root


def main():
    root = make_root()
    root.withdraw()               # the planner is its own window
    win = PlannerWindow(root, OfflineLink())
    win.title("Path Planner -- offline (no robot)")
    win.brainStatus.config(text="offline -- no robot (map, save and export work)", fg="#FF8C00")
    win.protocol("WM_DELETE_WINDOW", lambda: win.confirmClose() and root.destroy())
    root.mainloop()


if __name__ == "__main__":
    main()

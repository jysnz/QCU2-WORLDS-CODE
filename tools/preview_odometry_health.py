"""Open the planner with a simulated IMU and two tracking wheels."""
from pathlib import Path
from tempfile import TemporaryDirectory
import tkinter as tk

import path_planner
from path_planner_offline import OfflineLink


def main():
    with TemporaryDirectory() as sample:
        path_planner.AUTOSAVE_PATH = str(Path(sample) / "preview.json")
        root = tk.Tk()
        root.withdraw()
        planner = path_planner.PlannerWindow(root, OfflineLink())
        planner.title("Path Planner — Odometry health preview")
        planner.brainStatus.configure(text="Preview · Simulated sensor readings")
        planner.showOdomHealth("CGF")
        planner.protocol("WM_DELETE_WINDOW", root.destroy)
        planner.lift()
        root.mainloop()


if __name__ == "__main__":
    main()

"""Open the real planner offline with its scoring-level selector expanded."""
import os
import sys
import tempfile
import tkinter as tk
from tkinter import ttk

import path_planner
from path_planner_offline import OfflineLink


def main():
    with tempfile.TemporaryDirectory() as sample:
        path_planner.AUTOSAVE_PATH = os.path.join(sample, "sample.json")
        root = tk.Tk()
        root.withdraw()
        window = path_planner.PlannerWindow(root, OfflineLink())
        window.title("Path Planner — Lift to level preview (offline)")
        window.tabs.select(0)
        window.addBlock("liftToLevel")
        selector = next(w for w in window.paramFrame.winfo_children()
                        if isinstance(w, ttk.Combobox)
                        and str(w.cget("textvariable")) == str(window.paramWidgets["level"]))
        window.protocol("WM_DELETE_WINDOW", root.destroy)
        if "--buttons" not in sys.argv:
            window.after(350, lambda: selector.event_generate("<Down>"))
        if "--buttons" in sys.argv:
            window.title("Path Planner - Lift and claw buttons (offline)")
            window.tabs.select(1)
            def show_buttons():
                window.update_idletasks()
                canvas = window._tabCanvases[1]
                def find_button(widget):
                    if isinstance(widget, tk.Label) and widget.cget("text") == "Home lift":
                        return widget
                    for child in widget.winfo_children():
                        found = find_button(child)
                        if found is not None:
                            return found
                button = find_button(canvas)
                if button is not None:
                    top = canvas.canvasy(button.winfo_rooty() - canvas.winfo_rooty()) - 55
                    canvas.yview_moveto(max(0, top) / max(1, canvas.bbox("all")[3]))
            window.after(400, show_buttons)
        root.mainloop()


if __name__ == "__main__":
    main()

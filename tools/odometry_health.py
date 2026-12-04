"""Display labels shared by the path planner and its brain-screen mirror."""

SENSORS = ("IMU", "Vertical tracker", "Horizontal tracker")
STATES = {
    "G": ("Ready", "#68dfac"),
    "C": ("Calibrating", "#ffcf79"),
    "F": ("No signal", "#ff8d93"),
    "U": ("No data", "#a5b1c2"),
    "S": ("Stale", "#ffcf79"),
}


def parse_sample(field):
    stamp, _, codes = field.partition(",")
    if stamp.isdecimal() and len(codes) == len(SENSORS) and all(c in "GCF" for c in codes):
        return int(stamp), codes
    return None

"""Delete / rename of planner routes (planner_core.delete_auto_function / rename_auto_function).
Everything runs on copies in a temporary folder: the real src/ and tools/plans are not touched."""

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import planner_core as pc  # noqa: E402

START = [0.0, 0.0, 0.0]


class AutoFiles(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = self.tmp.name
        self.src = os.path.join(root, "src")
        self.inc = os.path.join(root, "include")
        self.plans = os.path.join(root, "plans")
        for d in (self.src, self.inc, self.plans):
            os.makedirs(d)
        self.cpp = os.path.join(self.src, "autonomous.cpp")
        self.hpp = os.path.join(self.inc, "autonomous.hpp")
        self.sel = os.path.join(self.src, "auton_select.cpp")
        with open(self.cpp, "w", newline="\r\n") as f:
            f.write('#include "main.h"\n\nvoid runAutonomous() {\n    autonSelect::run();\n}\n')
        with open(self.hpp, "w") as f:
            f.write("#pragma once\n\nvoid runAutonomous();\n")
        for name in ("alpha", "beta"):
            pc.write_auto_function(name, [], START, self.cpp, self.hpp)
            with open(os.path.join(self.plans, name + ".json"), "w") as f:
                f.write("{}")
        with open(self.sel, "w") as f:
            f.write('const Routine kRoutines[] = {\n'
                    '    {"alpha", "ALPHA", "full routine", alpha},\n'
                    '    {"beta", "MY BETA", "skills", beta},\n'
                    '};\n')
        self.kw = dict(cpp_path=self.cpp, hpp_path=self.hpp, select_path=self.sel,
                       plans_dir=self.plans, src_dirs=[self.src, self.inc])

    def tearDown(self):
        self.tmp.cleanup()

    def read(self, path):
        with open(path, newline="") as f:
            return f.read()

    def test_delete_removes_everything(self):
        removed = pc.delete_auto_function("alpha", **self.kw)
        self.assertEqual(pc.list_planner_functions(self.cpp), ["beta"])
        self.assertNotIn("alpha", self.read(self.hpp))
        self.assertNotIn("alpha", self.read(self.sel))
        self.assertIn("beta", self.read(self.sel))
        self.assertFalse(os.path.exists(os.path.join(self.plans, "alpha.json")))
        self.assertEqual(len(removed), 4)
        self.assertIn("\r\n", self.read(self.cpp))          # line endings kept

    def test_delete_refuses_last_routine_on_list(self):
        pc.delete_auto_function("alpha", **self.kw)
        with self.assertRaises(ValueError):
            pc.delete_auto_function("beta", **self.kw)
        self.assertEqual(pc.list_planner_functions(self.cpp), ["beta"])

    def test_delete_refuses_when_still_called(self):
        with open(os.path.join(self.src, "other.cpp"), "w") as f:
            f.write("void x() { alpha(); }\n")
        before = self.read(self.cpp)
        with self.assertRaises(ValueError) as ctx:
            pc.delete_auto_function("alpha", **self.kw)
        self.assertIn("other.cpp:1", str(ctx.exception))
        self.assertEqual(self.read(self.cpp), before)

    def test_rename_changes_everything(self):
        new = pc.rename_auto_function("alpha", "Gamma Route", **self.kw)
        self.assertEqual(new, "gamma_route")
        cpp = self.read(self.cpp)
        self.assertIn("// BEGIN planner: gamma_route", cpp)
        self.assertIn("// END planner: gamma_route", cpp)
        self.assertIn("void gamma_route() {", cpp)
        self.assertNotIn("alpha", cpp)
        self.assertIn("void gamma_route();", self.read(self.hpp))
        self.assertIn('{"gamma_route", "GAMMA ROUTE", "full routine", gamma_route},', self.read(self.sel))
        self.assertTrue(os.path.exists(os.path.join(self.plans, "gamma_route.json")))
        self.assertFalse(os.path.exists(os.path.join(self.plans, "alpha.json")))

    def test_rename_keeps_a_custom_label(self):
        pc.rename_auto_function("beta", "delta", **self.kw)
        self.assertIn('{"delta", "MY BETA", "skills", delta},', self.read(self.sel))

    def test_rename_refuses_a_taken_name(self):
        with self.assertRaises(ValueError):
            pc.rename_auto_function("alpha", "beta", **self.kw)
        with open(os.path.join(self.src, "functions.cpp"), "w") as f:
            f.write("void drive_home() {}\n")      # a hand-written function elsewhere
        with self.assertRaises(ValueError):
            pc.rename_auto_function("alpha", "drive_home", **self.kw)
        self.assertEqual(pc.list_planner_functions(self.cpp), ["alpha", "beta"])
        self.assertTrue(os.path.exists(os.path.join(self.plans, "alpha.json")))


if __name__ == "__main__":
    unittest.main()

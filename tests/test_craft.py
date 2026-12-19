"""The generated craft must match its own checks and the planner's delta-v needs."""
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "dunastrauss"))
import build_dunastrauss as build
import plan_transfer as plan

CRAFT = (ROOT / "craft" / "Dunastrauss.craft").read_text(encoding="utf-8")
CHECKS = json.loads((ROOT / "craft" / "Dunastrauss-checks.json").read_text(encoding="utf-8"))


class Craft(unittest.TestCase):
    def test_structure(self):
        tree = build.parse(CRAFT)
        parts = tree.nodes("PART")
        self.assertEqual(len(parts), CHECKS["part_count"])
        self.assertEqual(tree.get("ship"), "Dunastrauss")
        self.assertEqual(tree.get("vesselType"), "Probe")
        stages = {int(p.get("istg")) for p in parts if int(p.get("istg")) >= 0}
        self.assertEqual(stages, {0, 1, 2, 3, 4, 5})
        names = [p.get("part").rsplit("_", 1)[0] for p in parts]
        self.assertEqual(names.count("parachuteSingle"), 1)
        self.assertNotIn("parachuteRadial", names)
        self.assertNotIn("landingLeg1-2", names)          # the rover's wheels take the touchdown
        self.assertEqual(names.count("roverWheel1"), 4)
        self.assertEqual(names.count("smallRadialEngine"), 4)
        self.assertIn("probeStackSmall", names)           # crane
        self.assertIn("roverBody.v2", names)              # rover
        self.assertNotIn("mk1pod.v2", names)          # unmanned
        self.assertEqual(names.count("fairingSize1"), 1)
        # 4 on the rover (for Duna) + 4 on the transfer tank (cruise, 07.12.2026)
        self.assertEqual(names.count("solarPanels5"), 8)
        # Ground power while waiting on the pad; released together with the launch stage.
        clamps = [p for p in parts if p.get("part").startswith("launchClamp1_")]
        self.assertEqual(len(clamps), 2)
        self.assertTrue(all(p.get("istg") == "5" for p in clamps))
        fairing = next(p for p in parts if p.get("part").startswith("fairingSize1_"))
        xs = [x for m in fairing.nodes("MODULE") for x in m.nodes("XSECTION")]
        profile = [(float(x.get("h")), float(x.get("r"))) for x in xs]
        # 07.12.2026 on the pad: the wheels (radius 1.67 m) stuck out of the old fairing.
        self.assertEqual(build.fairing_gaps(profile), [])
        self.assertLessEqual(max(r for _, r in profile), 2.0)

    def test_old_fairing_is_caught(self):
        old = [(0, .625), (.4, 1.0), (.7, 1.33), (2.0, 1.33), (2.9, 1.15), (3.5, .8), (3.9, .45), (4.1, .2)]
        self.assertIn("RoveMax M1 wheels", [g[0] for g in build.fairing_gaps(old)])
        # first fix (07.12.2026), still poked through: the 0.17 m offset was missing
        first_fix = [(0, .625), (.15, 1.2), (.3, 1.8), (1.65, 1.8), (1.85, 1.3), (2.7, 1.25),
                     (3.1, 1.1), (3.5, .6), (3.7, .3)]
        self.assertIn("RoveMax M1 wheels", [g[0] for g in build.fairing_gaps(first_fix)])

    def test_every_window_is_covered_by_the_transfer_stage(self):
        system = plan.stock_system(0.0)
        windows, _ = plan.find_windows(system, "Kerbin", "Duna", 3)
        dv = CHECKS["ideal_vacuum_delta_v_m_s"]
        for w in windows:
            need = w.eject_dv + plan.ASSUMED["course_corrections"] + w.capture_circular_dv
            self.assertGreater(dv["transfer"], 1.15 * need, (w.depart_ut, need))
        self.assertGreater(dv["skycrane"], 2 * plan.ASSUMED["duna_landing_with_parachutes"])

    def test_rover_release_is_not_staged(self):
        """The TD-06 under the crane is fired by the autopilot after touchdown only."""
        parts = build.parse(CRAFT).nodes("PART")
        release = next(p for p in parts if p.get("part").startswith("Decoupler.0_"))
        self.assertEqual(release.get("istg"), "-1")
        module = next(m for m in release.nodes("MODULE") if m.get("name") == "ModuleDecouple")
        self.assertEqual(module.get("stagingEnabled"), "False")

    def test_rover_lies_flat_and_faces_forward(self):
        """RoveMate's long axis must point forward (+z), or the wheels cannot drive."""
        parts = build.parse(CRAFT).nodes("PART")
        body = next(p for p in parts if p.get("part").startswith("roverBody.v2_"))
        q = build.vector(body.get("rot") + ",0")[:3] + (float(body.get("rot").split(",")[3]),)
        forward = build.rotate(q, (0, 1, 0))
        self.assertAlmostEqual(forward[2], 1.0, places=6)

    def test_crane_engines_point_down_and_out(self):
        parts = build.parse(CRAFT).nodes("PART")
        for p in parts:
            if p.get("part").startswith("smallRadialEngine_"):
                q = tuple(float(v) for v in p.get("rot").split(","))
                exhaust = build.rotate(q, (0, -1, 0))
                pos = build.vector(p.get("pos"))
                self.assertLess(exhaust[1], -0.85)                     # mostly down
                outward = exhaust[0] * pos[0] + exhaust[2] * pos[2]
                self.assertGreater(outward, 0)                         # away from the rover


if __name__ == "__main__":
    unittest.main()

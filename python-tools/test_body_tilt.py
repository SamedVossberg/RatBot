"""Body tilt (the Xbox right stick) on the robot: firmware/ratbot_robot/include/bodyTilt.h.

The host test (test_host/test_tilt.cpp) checks its behaviour and the joints' travel. Here every pose it can send,
1 deg past the edge of the reachable tilt included, is checked against the safety margins the trots, the get-up and
the jumps keep (squro_gait), and its leg constants against the GUI's own. Needs a C++17 compiler (c++)."""
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent
FIRMWARE = ROOT.parent / 'firmware' / 'ratbot_robot'
HEADER = (FIRMWARE / 'include' / 'bodyTilt.h').read_text()
sys.path.insert(0, str(ROOT / 'ratbot'))
import squro_gait as g
from leg_designs import BIOMIMETIC
from squro_solver import FRONT, HIND


def constant(name):
    """The numbers of a constexpr in bodyTilt.h."""
    body = re.search(rf'constexpr \w+ {name}(?:\[\d*\])? = ([^;]*)', HEADER).group(1)
    return [float(v.rstrip('f')) for v in re.findall(r'-?\d+\.?\d*f?', body)]


class ConstantTests(unittest.TestCase):
    def test_the_tilt_starts_from_the_guis_standing_pose(self):
        for mine, theirs in zip(constant('STANCE_DEG'), g.standing_positions(BIOMIMETIC)):
            self.assertAlmostEqual(mine, theirs, places=3)

    def test_leg_geometry_matches_the_solver(self):
        for spec, name in ((FRONT, 'FRONT'), (HIND, 'HIND')):
            reach = g.STAND_REACH_FRONT if spec is FRONT else -g.STAND_REACH_HIND
            expected = [spec.l2, spec.foot_offset, spec.branch, *spec.mount_pose, spec.contact_radius,
                        spec.stance[0] + reach]
            for mine, theirs in zip(constant(name), expected):
                self.assertAlmostEqual(mine, theirs, places=3)
        self.assertEqual(constant('AXIS'), [-x for x in g.SHOULDER_AXIS_X])


@unittest.skipUnless(shutil.which('c++'), 'needs a C++ compiler')
class FirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = str(Path(cls.tmp.name) / 'q8-tilt')
        subprocess.run(['c++', '-std=c++17', '-O2', '-I', 'include', 'test_host/test_tilt.cpp', '-o', cls.exe],
                       cwd=FIRMWARE, check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_host_checks(self):
        result = subprocess.run([self.exe], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('0 outside the travel', result.stdout)

    def test_every_pose_keeps_the_gait_margins(self):
        lines = subprocess.run([self.exe, 'dump'], capture_output=True, text=True, check=True).stdout.splitlines()
        self.assertGreater(len(lines), 4000)
        solvers = BIOMIMETIC.leg_solvers()
        worst = {'gap': float('inf'), 'change': float('inf'), 'fold': float('inf'), 'clearance': float('inf')}
        for line in lines:
            pose = [float(v) for v in line.split()]
            m = g.margins(BIOMIMETIC, [pose], 20)
            for k in ('gap', 'change', 'fold'):
                worst[k] = min(worst[k], m[k])
            # Each foot stands on the floor, wherever the tilt puts it: elbow or knee above that foot's own floor.
            for leg, solver in enumerate(solvers):
                p = solver.pivots(*pose[2 * leg:2 * leg + 2])
                worst['clearance'] = min(worst['clearance'], p['F'][1] + solver.contact_radius - p['E'][1])
        self.assertGreaterEqual(worst['gap'], g.MIN_LEG_GAP, worst)
        self.assertGreaterEqual(worst['change'], g.CHANGE_POINT_MARGIN, worst)
        self.assertGreaterEqual(worst['fold'], g.MIN_FOLD, worst)
        self.assertGreaterEqual(worst['clearance'], g.MIN_CLEARANCE, worst)


if __name__ == '__main__':
    unittest.main()

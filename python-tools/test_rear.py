"""Rearing (U): the table's limits, the StandUp sequence from standing, the GUI key, and the full MuJoCo model."""
import os
os.environ.setdefault('SDL_VIDEODRIVER', 'dummy')
os.environ.setdefault('SDL_AUDIODRIVER', 'dummy')
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'ratbot'))
import recovery as rc
import robot_view as rv
import squro_gait as sg
import stand_up as su
from leg_designs import BIOMIMETIC
from test_stand_up import RESTING, FakeRobot
from test_recovery import SimRobot
import test_startup_gui      # as a module: a TestCase imported by name would run here again
from test_startup_gui import FakeLink, key
from test_leg_detection import HANGING, SQURO_WALLS

TABLE = rc.RecoveryTable(BIOMIMETIC, rc.REAR_FILE)
META = json.loads((Path(sg.GAIT_DIR) / rc.REAR_FILE).read_text())


class TableTests(unittest.TestCase):
    def test_the_table_keeps_the_leg_limits(self):
        self.assertIsNone(rc.unsafe_reason(BIOMIMETIC, TABLE.frames))
        self.assertEqual(TABLE.frame_ms, 5.0)
        # It reared and landed in every condition of the full-model grid it was checked on.
        self.assertEqual(META['full_model']['reared_and_landed'], 1.0)


class SequenceTests(unittest.TestCase):
    def test_from_standing_it_plays_every_frame_then_stands_again(self):
        clock = [0.0]
        robot = FakeRobot(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])

        def drive(seconds, dt=0.005):
            for _ in range(round(seconds / dt)):
                while robot.replies:
                    sequence.feed(robot.replies.pop(0))
                sequence.update()
                clock[0] += dt

        sequence.toggle()
        drive(10.0)
        self.assertEqual(sequence.stage, 'standing')
        start = len(robot.moves)
        self.assertTrue(sequence.get_up(TABLE))
        drive(TABLE.duration_s + 10.0)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        moves = robot.moves[start:]
        self.assertEqual([p for p, ms in moves if ms == 0], TABLE.frames)
        for got, want in zip(moves[-1][0], sg.standing_positions(BIOMIMETIC)):
            self.assertAlmostEqual(got, want, delta=0.05)


class GuiTests(unittest.TestCase):
    gui = test_startup_gui.StartupGuiTests
    setUp, tearDown, run_gui = gui.setUp, gui.tearDown, gui.run_gui

    def test_u_while_standing_reads_the_legs_and_plays_the_table(self):
        import pygame
        init = su.StandUp.__init__

        def standing(self, *args, **kwargs):     # skip the stand-up itself (tested above)
            init(self, *args, **kwargs)
            self.stage = 'standing'

        link = FakeLink(HANGING, SQURO_WALLS)
        with patch.object(su.StandUp, '__init__', standing):
            marks = self.run_gui(link, {5: ('rear', key(pygame.K_u))}, frames=900, argv=('--legs', 'BIOMIMETIC'))
        after = link.calls[marks['rear']:]
        kinds = [c[0] for c in after]
        self.assertLess(kinds.index('telemetry'), kinds.index('arm'))
        played = [c[1] for c in after if c[0] == 'move' and c[2] == 0]
        self.assertTrue(played, 'no table frame went out')
        self.assertEqual(played[0], TABLE.frames[0])
        self.assertTrue(all(p in TABLE.frames for p in played))


@unittest.skipUnless(rv.available(), 'mujoco or the model files are not installed')
class FullModelTests(unittest.TestCase):
    def test_rears_on_hind_feet_and_tail_then_stands(self):
        import mujoco
        from gait_sim import GaitSim
        for kp in (1.0, 1.5):
            with self.subTest(kp=kp):
                sim = GaitSim(BIOMIMETIC, kp_scale=kp)
                m, d = sim.model, sim.data
                floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
                front = {g for g in range(m.ngeom) if any(
                    m.joint(j).name[:2] in ('FL', 'FR') for b in self._ancestors(m, m.geom_bodyid[g])
                    for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]))}
                tail = {g for g in range(m.ngeom) if '_tail_' in (m.geom(g).name or '') and 'rump' not in m.geom(g).name}
                sim.run_until(0.5)
                robot = SimRobot(sim)
                sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: d.time)
                sequence.toggle()                                 # T, then U once standing
                rear, played = [], None
                end = d.time + 30.0
                while d.time < end and not (played is not None and sequence.stage == 'standing'):
                    while robot.replies:
                        sequence.feed(robot.replies.pop(0))
                    if sequence.stage == 'standing' and played is None:
                        self.assertTrue(sequence.get_up(TABLE))
                    sequence.update()
                    if sequence.stage == 'recovering':
                        played = played if played is not None else d.time
                        t = d.time - played
                        if META['rear_s'][0] + 0.5 <= t < META['rear_s'][1]:
                            touch = {c.geom1 if c.geom2 == floor else c.geom2 for c in d.contact[:d.ncon]
                                     if floor in (c.geom1, c.geom2)}
                            rear.append(not touch & front and bool(touch & tail))
                    sim.run_until(d.time + 0.005)
                sim.run_until(d.time + 1.0)
                self.assertEqual(sequence.stage, 'standing', sequence.error)
                self.assertGreater(sum(rear) / max(1, len(rear)), 0.95, 'not up on hind feet and tail')
                self.assertGreater(d.xmat[sim.base].reshape(3, 3)[2, 2], 0.9)
                self.assertGreater(d.xpos[sim.base][2], 0.05)

    @staticmethod
    def _ancestors(m, b):
        while b > 0:
            yield b
            b = m.body_parentid[b]


if __name__ == '__main__':
    unittest.main()

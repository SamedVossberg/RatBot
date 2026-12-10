"""Rearing (U): the table, U up and U again down through StandUp, the GUI key, and the full MuJoCo model."""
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
UP, DOWN = TABLE.frames[:TABLE.hold + 1], TABLE.frames[TABLE.hold:]
STANDING = sg.standing_positions(BIOMIMETIC)


class TableTests(unittest.TestCase):
    def test_the_table_keeps_the_leg_limits_and_starts_and_ends_standing(self):
        self.assertIsNone(rc.unsafe_reason(BIOMIMETIC, TABLE.frames))
        self.assertEqual(TABLE.frame_ms, 5.0)
        self.assertTrue(0 < TABLE.hold < len(TABLE.frames) - 1)
        for frame in (TABLE.frames[0], TABLE.frames[-1]):          # no jump when U is pressed or after it
            for got, want in zip(frame, STANDING):
                self.assertAlmostEqual(got, want, delta=0.01)
        # It reared, held and came down in every condition of the full-model grid it was checked on.
        self.assertEqual(META['full_model']['reared_and_landed'], 1.0)

    def test_the_get_up_table_has_no_hold_frame(self):
        self.assertIsNone(rc.RecoveryTable(BIOMIMETIC).hold)


def _drive(sequence, robot, clock, seconds, dt=0.005):
    for _ in range(round(seconds / dt)):
        while robot.replies:
            sequence.feed(robot.replies.pop(0))
        sequence.update()
        clock[0] += dt


class SequenceTests(unittest.TestCase):
    def test_u_rears_and_holds_u_again_comes_down_to_standing(self):
        clock = [0.0]
        robot = FakeRobot(list(RESTING))
        sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: clock[0])
        self.assertFalse(sequence.rear(TABLE))                       # not before standing
        sequence.toggle()
        _drive(sequence, robot, clock, 10.0)
        self.assertEqual(sequence.stage, 'standing')

        start = len(robot.moves)
        self.assertTrue(sequence.rear(TABLE))
        _drive(sequence, robot, clock, len(UP) * TABLE.frame_ms / 1000 + 0.1)
        self.assertEqual(sequence.stage, 'recovering')               # the hold settles before the read-back
        _drive(sequence, robot, clock, 5.0)                          # held well past the table
        self.assertEqual(sequence.stage, 'reared', sequence.error)
        self.assertEqual([p for p, ms in robot.moves[start:] if ms == 0], UP)
        self.assertFalse(sequence.toggle())                          # T does nothing while reared

        start = len(robot.moves)
        self.assertTrue(sequence.rear(TABLE))
        _drive(sequence, robot, clock, len(DOWN) * TABLE.frame_ms / 1000 + 5.0)
        self.assertEqual(sequence.stage, 'standing', sequence.error)
        self.assertEqual([p for p, ms in robot.moves[start:] if ms == 0], DOWN)
        for got, want in zip(robot.moves[-1][0], STANDING):
            self.assertAlmostEqual(got, want, delta=0.05)


class GuiTests(unittest.TestCase):
    gui = test_startup_gui.StartupGuiTests
    setUp, tearDown, run_gui = gui.setUp, gui.tearDown, gui.run_gui

    def _press_u(self, stage, commanded):
        import pygame
        init = su.StandUp.__init__

        def holding(self, *args, **kwargs):     # skip the stand-up itself (tested above)
            init(self, *args, **kwargs)
            self.stage, self._commanded, self._armed = stage, list(commanded), True

        link = FakeLink(HANGING, SQURO_WALLS)
        with patch.object(su.StandUp, '__init__', holding):
            marks = self.run_gui(link, {5: ('rear', key(pygame.K_u))}, frames=900, argv=('--legs', 'BIOMIMETIC'))
        return [c[1] for c in link.calls[marks['rear']:] if c[0] == 'move' and c[2] == 0]

    def test_u_while_standing_plays_the_way_up_only(self):
        played = self._press_u('standing', STANDING)
        self.assertTrue(played, 'no table frame went out')
        self.assertEqual(played[0], UP[0])
        self.assertTrue(all(p in UP for p in played))

    def test_u_while_reared_plays_the_way_down(self):
        played = self._press_u('reared', UP[-1])
        self.assertTrue(played, 'no table frame went out')
        self.assertEqual(played[0], DOWN[0])
        self.assertTrue(all(p in DOWN for p in played))


@unittest.skipUnless(rv.available(), 'mujoco or the model files are not installed')
class FullModelTests(unittest.TestCase):
    def test_rears_holds_and_comes_down_with_a_soft_or_a_stiff_tail(self):
        import mujoco
        from gait_sim import GaitSim
        # Tail bending stiffness (N m^2; None: the model's rigid tail) and servo stiffness.
        for tail_ei, kp in ((3e-4, 1.0), (3e-3, 1.5), (None, 1.0)):
            with self.subTest(tail_ei=tail_ei, kp=kp):
                sim = GaitSim(BIOMIMETIC, kp_scale=kp, tail_ei=tail_ei)
                m, d = sim.model, sim.data
                floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'floor')
                front = {g for g in range(m.ngeom) if any(
                    m.joint(j).name[:2] in ('FL', 'FR') for b in self._ancestors(m, m.geom_bodyid[g])
                    for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]))}
                tail = {g for g in range(m.ngeom) if '_tail_' in (m.geom(g).name or '')}   # the tail and its root
                sim.run_until(0.5)
                robot = SimRobot(sim)
                sequence = su.StandUp(BIOMIMETIC, robot, clock=lambda: d.time)

                def until(stage, seconds):
                    end = d.time + seconds
                    while d.time < end and sequence.stage != stage:
                        while robot.replies:
                            sequence.feed(robot.replies.pop(0))
                        sequence.update()
                        sim.run_until(d.time + 0.005)
                        rolls.append(abs(d.xmat[sim.base][7]))
                    self.assertEqual(sequence.stage, stage, sequence.error)

                rolls = []
                sequence.toggle()                                       # T
                until('standing', 10.0)
                self.assertTrue(sequence.rear(TABLE))                   # U
                until('reared', 15.0)
                held, end = [], d.time + 2.0                            # waiting for the second U
                while d.time < end:
                    touch = {c.geom1 if c.geom2 == floor else c.geom2 for c in d.contact[:d.ncon]
                             if floor in (c.geom1, c.geom2)}
                    held.append(not touch & front and bool(touch & tail))
                    sim.run_until(d.time + 0.01)
                self.assertTrue(all(held), 'not up on the hind feet and tail while held')
                self.assertTrue(sequence.rear(TABLE))                   # U again
                until('standing', 15.0)
                sim.run_until(d.time + 1.0)
                self.assertLess(max(rolls), 0.17, 'rolled more than 10 deg')
                self.assertGreater(d.xmat[sim.base].reshape(3, 3)[2, 2], 0.95)
                self.assertGreater(d.xpos[sim.base][2], 0.058)

    @staticmethod
    def _ancestors(m, b):
        while b > 0:
            yield b
            b = m.body_parentid[b]


if __name__ == '__main__':
    unittest.main()

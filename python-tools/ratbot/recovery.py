"""Getting up after a fall, for the biomimetic (SQuRo) legs (F).

The robot has no IMU, so it cannot tell how it lies. One open-loop motion has to
work from its back and from either side:

1. It holds a pose (every crank towards the low end of its travel) for 1.5 s.
   Lying on its side, the robot then rolls onto its back; lying on its back, it
   stays there.
2. The legs then roll it over a side and onto its feet, ending in the CAD stance.
   StandUp then raises it to the standing pose as after T.

The motion was found by a search on the full MuJoCo model
(robot/rl/tools/recovery_table.py), which scored every candidate from the back
and both sides under random foot friction, servo stiffness, solver settings and
starting tilt, so a motion that only works in one of them was not kept. The
table records how often it stood on a fixed grid of those conditions, per start.

The learned stand-up policy (robot/rl, Rat-Recovery-Flat) is not used: it reads
gravity and the gyro, and its motion crosses the legs and folds the knees to
7 deg, which the training model, without collision geometry on the pushrods and
cranks, did not stop.

Every frame keeps the trots' limits (squro_gait): each leg on its own inverse-
kinematics branch, 25 deg from a change point, elbows and knees folded no
tighter than 40 deg, front and hind legs 18 mm apart. The floor clearance does
not apply to a robot that lies down. A table that breaks one does not load.
Frames go out like the learned gaits': 200 Hz, move time 0, picked by the clock.
"""

import json
import os

from squro_gait import (CHANGE_POINT_MARGIN, GAIT_DIR, LEGS, MIN_FOLD, MIN_LEG_GAP, TABLE_P_GAIN,
                        table_margins)

RECOVERY_FILE = 'ratbot_recovery.json'
# Rearing (U): from standing up on the hind feet and the tail and held at frame
# 'hold'; U again plays the rest, back to standing (StandUp.rear). Same format and
# limits; keyframes searched on the full MuJoCo model with a flexible tail, softer and
# stiffer servos and sideways pushes (robot/rl, tools/rear_search.py, tools/rear_table.py).
REAR_FILE = 'ratbot_rear.json'
# Jumps (J, K): from standing, played once, then up to the standing pose again
# (StandUp.jump). A level jump: the score paid the body's and the feet's rise and
# the time in the air, less the body's tilt. Made on the full MuJoCo model
# (robot/rl, Rat-Jump-Ref-Flat, tools/jump_table.py). K's jump was made for P
# gain 800, which the firmware sets for it on request (special command 12).
JUMP_FILE = 'ratbot_jump_level.json'
HIGH_JUMP_FILE = 'ratbot_jump_level_p800.json'
HIGH_JUMP_P_GAIN = 800


def unsafe_reason(design, frames):
    """Why these frames break a leg limit, or None."""
    solvers = design.leg_solvers()
    for index, pose in enumerate(frames):
        for leg, solver in enumerate(solvers):
            q1, q2 = pose[leg * 2: leg * 2 + 2]
            a1, a2, ok = solver.ik_solve(*solver.pivots(q1, q2)['F'])
            if not ok or abs(a1 - q1) > 0.5 or abs(a2 - q2) > 0.5:
                return f'frame {index} puts {LEGS[leg]} off its own branch'
    m = table_margins(design, frames)
    if m['change'] < CHANGE_POINT_MARGIN:
        return f'a linkage comes within {m["change"]:.0f} deg of a change point'
    if m['fold'] < MIN_FOLD:
        return f'an elbow or knee folds to {m["fold"]:.0f} deg'
    if m['gap'] < MIN_LEG_GAP:
        return f'front and hind legs come within {m["gap"]:.1f} mm'
    return None


class RecoveryTable:
    """The get-up motion: frames of the 8 leg joints (GUI degrees), played once."""

    def __init__(self, design, filename=RECOVERY_FILE, directory=GAIT_DIR, p_gains=(TABLE_P_GAIN,)):
        """``p_gains``: the servo P gains this table may be played at; StandUp sets
        any other than TABLE_P_GAIN before the table and restores it after."""
        with open(os.path.join(directory, filename)) as f:
            table = json.load(f)
        if table.get('p_gain') not in p_gains:
            raise ValueError(f'{filename} was made for P gain {table.get("p_gain")}, '
                             f'the firmware writes {" or ".join(str(g) for g in p_gains)}')
        self.p_gain = table['p_gain']
        self.frames = [[float(a) for a in frame] for frame in table['frames']]
        if not self.frames or any(len(frame) != 8 for frame in self.frames):
            raise ValueError(f'{filename}: every frame needs 8 joint angles')
        reason = unsafe_reason(design, self.frames)
        if reason:
            raise ValueError(f'{filename}: {reason}')
        self.hold = table.get('hold')        # rearing: the frame held between the two U presses
        if self.hold is not None and not 0 <= self.hold < len(self.frames):
            raise ValueError(f'{filename}: hold frame {self.hold} is not one of its {len(self.frames)} frames')
        self.frame_ms = 1000.0 / table['rate_hz']
        self.duration_s = len(self.frames) * self.frame_ms / 1000.0
        self.stood = table.get('full_model_stood', {})   # start -> share of the grid it stood from

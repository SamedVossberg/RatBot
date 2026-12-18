"""Symmetry calibration: per-joint offsets and a shared left/right gait range.

Legs bent a little, or cranks keyed a little apart, put a left and a right leg in different places for the same
command, so the robot stands and walks crooked. symmetry_calibration.py sweeps every leg joint to its stops from the
standing pose, its partner held at the standing angle on both sides; ``solve`` then takes, for each joint of the
front pair and of the hind pair:

* the stop the pair is lined up on: of the directions in which both sides met a stop, the more restrictive one, the
  stop nearer the standing pose, which limits the gait first;
* on that stop, the side that stops sooner keeps its offset and the other side's offset moves by the difference, so
  both meet it at the same commanded angle;
* one range for both sides: in each direction the tighter of the two stops after that shift, less RANGE_MARGIN. A
  direction in which neither side met a stop stays open. It goes to the log only; the calibration stores every range
  open (see solve).

The robot keeps the result (firmware include/jointTrim.h): it adds the offsets to every leg goal and takes them off
every reading, so angles here are model angles in the calibration already in use, and new offsets add to it. Only gait
motion is clamped to the range (``clamp``), since it was measured near the standing pose with each partner held there.
"""

from servo_health import LEGS

NO_LIMIT = 1000.0         # firmware JointTrim::NO_LIMIT, the wire value of an open range end
MAX_OFFSET = 30.0         # deg; the robot refuses more: a crank a screw hole off is 90 deg, not a bent part
RANGE_MARGIN = 2.0        # deg kept inside a stop, so the gait does not press on it
PAIRS = (('front', 0, 1), ('hind', 2, 3))
PARTS = (('q1', 0, 'elbow'), ('q2', 1, 'shoulder'))


def near_turn(angle, reference):
    """``angle`` moved by whole turns to within half a turn of ``reference``."""
    return angle - 360.0 * round((angle - reference) / 360.0)


def clamp(angle, low, high):
    """A model angle (whole turns allowed) inside [low, high] on its own turn; None leaves that end open.

    As the firmware's JointTrim::clamp: the turn is taken around the range's middle, or with one end set a quarter
    turn inside it, so an angle a little past an end is clamped to it.
    """
    if low is None and high is None:
        return angle
    if low is not None and high is not None:
        centre = 0.5 * (low + high)
    else:
        centre = low + 90.0 if low is not None else high - 90.0
    turn = 360.0 * round((angle - centre) / 360.0)
    local = angle - turn
    if low is not None:
        local = max(low, local)
    if high is not None:
        local = min(high, local)
    return local + turn


def empty():
    """No calibration: no offsets, every range end open."""
    return {'offsets': [0.0] * 8, 'low': [None] * 8, 'high': [None] * 8}


def _stops(measurement, leg, part, stance):
    """{+1: stop, -1: stop} for the directions in which this joint met a stop, near the stance's turn."""
    found = {}
    for direction, sign in ((1, '+'), (-1, '-')):
        entry = measurement.get(f'{LEGS[leg]}.{part}{sign}')
        if entry and entry['kind'] == 'contact' and entry['stop'] is not None:
            found[direction] = near_turn(entry['stop'], stance)
    return found


def _fmt(stops):
    ends = [f'{stops[d]:+.1f}' if d in stops else 'open' for d in (-1, 1)]
    return f'{ends[0]} .. {ends[1]}'


def solve(measurement, stance, current=None):
    """The new calibration from the sweeps.

    measurement: leg_detection.measurements_from entries keyed 'FL.q1+' etc., swept from ``stance`` (8 model
    angles, FL FR BL BR). current: the calibration in use ({'offsets', 'low', 'high'}, None for an open end).
    Returns {'offsets', 'low', 'high', 'range', 'lines', 'problems'}: lines describe each pair for the log, problems
    what could not be calibrated (that pair keeps its offsets and gets no range).

    'low' and 'high', the range the robot clamps gait frames to, are always open; 'range' ({'low', 'high'}) holds the
    measured one for the log. It was measured with each partner joint held at its standing angle, but every gait moves
    both joints of a leg, and a joint's stops move with its partner: clamped to it, the IMU trot's front elbows, which
    reach 104 deg (116 with the policy's correction), stopped at 79.6 and the robot no longer walked (2026-12-18).
    """
    current = current or empty()
    offsets = list(current['offsets'])
    low, high = [None] * 8, [None] * 8
    lines, problems = [], []
    for pair, left, right in PAIRS:
        for part, index, joint_name in PARTS:
            joints = (left * 2 + index, right * 2 + index)
            reference = stance[joints[0]]
            stops = [_stops(measurement, leg, part, reference) for leg in (left, right)]
            title = f'{pair.capitalize()} {joint_name} ({part})'
            seen = (f'{LEGS[left]} {_fmt(stops[0])}, {LEGS[right]} {_fmt(stops[1])} '
                    f'(standing {reference:+.1f})')
            both = [d for d in (1, -1) if d in stops[0] and d in stops[1]]
            shift = [0.0, 0.0]
            if both:
                # The more restrictive stop: nearer the standing pose, so it limits the gait first.
                direction = min(both, key=lambda d: abs(0.5 * (stops[0][d] + stops[1][d]) - reference))
                ends = [stops[0][direction], stops[1][direction]]
                tight = min(ends) if direction > 0 else max(ends)
                shift = [end - tight for end in ends]
                moved = [offsets[j] + s for j, s in zip(joints, shift)]
                if any(abs(m) > MAX_OFFSET for m in moved):
                    problems.append(f'{title}: the sides are {abs(ends[0] - ends[1]):.0f} deg apart, more than '
                                    f'{MAX_OFFSET:.0f}; check that crank is not a screw hole off. Left as it was.')
                    lines.append(f'{title}: {seen}; not changed.')
                    continue
                for j, m in zip(joints, moved):
                    offsets[j] = m
                side = LEGS[left] if shift[0] else LEGS[right] if shift[1] else None
                change = (f'{side} offset {shift[0] or shift[1]:+.1f} deg' if side else 'already symmetric')
                aligned = f'lined up on the {"+" if direction > 0 else "-"} stop ({tight:+.1f}), {change}'
            else:
                problems.append(f'{title}: no stop met on both sides, so it cannot be lined up; offsets left as '
                                f'they were.')
                aligned = 'no stop on both sides, offsets unchanged'
            # One range for both sides: the tighter stop each way, after the shift, less the margin.
            ends = {}
            for direction in (1, -1):
                shifted = [stops[k][direction] - shift[k] for k in (0, 1) if direction in stops[k]]
                if not shifted:
                    continue
                end = (min(shifted) if direction > 0 else max(shifted)) - direction * RANGE_MARGIN
                if (end - reference) * direction <= 0:
                    problems.append(f'{title}: a stop within {RANGE_MARGIN:.0f} deg of the standing pose; that end '
                                    f'stays open.')
                    continue
                ends[direction] = end
            for j in joints:
                low[j], high[j] = ends.get(-1), ends.get(1)
            lines.append(f'{title}: {seen}; {aligned}; range {_fmt(ends)}.')
    return {'offsets': offsets, 'low': [None] * 8, 'high': [None] * 8, 'range': {'low': low, 'high': high},
            'lines': lines, 'problems': problems}


def wire_values(calibration):
    """The three lists the robot takes (special command 15): offsets, lows and highs, open ends as +-NO_LIMIT."""
    lows = [-NO_LIMIT if v is None else v for v in calibration['low']]
    highs = [NO_LIMIT if v is None else v for v in calibration['high']]
    return list(calibration['offsets']), lows, highs


def same(a, b, tolerance=0.06):
    """True if two calibrations agree to the reply's 0.1 deg."""
    def close(x, y):
        return (x is None and y is None) or (x is not None and y is not None and abs(x - y) <= tolerance)
    return all(close(x, y) for key in ('offsets', 'low', 'high') for x, y in zip(a[key], b[key]))


def describe(calibration):
    """One line: the offsets in use, FL FR BL BR."""
    parts = []
    for leg in range(4):
        q1, q2 = calibration['offsets'][leg * 2: leg * 2 + 2]
        parts.append(f'{LEGS[leg]} {q1:+.1f}/{q2:+.1f}')
    return 'offsets (elbow/shoulder deg) ' + ', '.join(parts)

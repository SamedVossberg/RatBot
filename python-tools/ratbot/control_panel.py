"""Keyboard/joystick reference and the selected gait's illustration."""
from pathlib import Path
import pygame
import eth_theme as eth
from calibration_panel import CalibrationPanel
from control_config import KEYBOARD_MAPPING
from leg_designs import DEFAULT_DESIGN, design_for
from pose_preview import DESCRIPTIONS, PREVIEW_SIZE, make_preview, preview_key
from startup_panel import StartupPanel, diagnosis_body
from steering_knob import SteeringKnob

WINDOW_SIZE = (1280, 800)
# Where the picture (gait illustration or the 3D model) sits in the window.
PICTURE = pygame.Rect((440, 158), PREVIEW_SIZE)
# The steering knob (3D control) sits in the picture's bottom right corner.
KNOB_CENTRE = (PICTURE.right - 115, PICTURE.bottom - 134)
DIRECTION_NAMES = {'f': 'forward', 'b': 'backward', 'l': 'turning left', 'r': 'turning right',
                   'fl': 'curving left', 'fr': 'curving right'}
# Over the 3D view while walking; forward names the gait G selected.
WALKING_TITLES = {'b': 'Walking backward', 'l': 'Turning left', 'r': 'Turning right',
                  'fl': 'Curving left', 'fr': 'Curving right'}
STAGE_TITLES = {'released': 'Legs released', 'measuring': 'Reading the joints',
                'capping': 'Setting servo output', 'rising': 'Standing up', 'standing': 'Standing',
                'lowering': 'Lying down', 'crouched': 'Crouched', 'checking': 'Checking the joints'}
DOUBLE_CLICK_S = 0.4


class ControlPanel:
    def __init__(self, assets_dir, use_joystick=False, joystick_mapping=None,
                 design_key=DEFAULT_DESIGN, model_view=True):
        self.fonts = {size: pygame.font.Font(None, size) for size in (18, 20, 23, 26, 32, 44)}
        self.assets_root = Path(assets_dir)
        self._sets = {}
        self.design_key = design_key
        self.previews = self._load(design_key)
        self.calibration_view = CalibrationPanel()
        self.startup_view = StartupPanel()
        self._joystick, self._mapping = use_joystick, joystick_mapping
        self._standing = {}
        self.controls = self._make_controls(use_joystick, joystick_mapping, design_for(design_key))
        self.startup_controls = self._make_startup_controls()
        self.active_preview = None
        # The live MuJoCo model replaces the schematic for legs it models; it
        # starts on the first frame that shows it (see _model_view).
        self.model_view_enabled = model_view
        self.robot_view = None
        self._drag = None
        self._last_click = -1.0
        self.knob = SteeringKnob(KNOB_CENTRE)
        self._knob_shown = False
        self._imu_walk = None

    def _load(self, design_key):
        """Pictures for one leg design, cached so a swap back is instant."""
        if design_key in self._sets:
            return self._sets[design_key]
        design = design_for(design_key)
        # Designs keep their pictures in their own folder. Older checkouts put
        # the five-bar set straight in docs/poses, so fall back to that.
        folders = [self.assets_root / design.asset_dir, self.assets_root]
        pictures = {}
        for name in DESCRIPTIONS:
            picture = None
            for folder in folders:
                try:
                    picture = pygame.image.load(str(folder / f'{name.lower()}.png'))
                    break
                except (OSError, pygame.error):
                    continue
            if picture is None:
                # Source checkouts and packaged apps both remain usable if an
                # asset is missing; drawing it costs a moment instead.
                picture = make_preview(name, design)
            pictures[name] = pygame.transform.smoothscale(picture, PREVIEW_SIZE)
        self._sets[design_key] = pictures
        return pictures

    def set_design(self, design_key):
        """Show the fitted design's pictures from now on."""
        if self.robot_view is not None and self.robot_view.design.key != design_key:
            self.robot_view.close()
            self.robot_view = None
        self.design_key = design_key
        self.previews = self._load(design_key)
        self.controls = self._make_controls(self._joystick, self._mapping, design_for(design_key))

    def _model_view(self, design):
        """The running 3D view for this design, started on first use. None for
        a design without a model, and from then on if MuJoCo or the model
        files are missing or the view failed: the schematic stays."""
        if not (self.model_view_enabled and design.per_leg):
            return None
        if self.robot_view is None:
            from robot_view import RobotView
            self.robot_view = RobotView.create(design, size=PREVIEW_SIZE)
            if self.robot_view is None:
                self.model_view_enabled = False
                return None
        return None if self.robot_view.error else self.robot_view

    def robot_command(self, positions, move_ms):
        """q8_espnow listener: the 3D view shows every leg command sent."""
        view = self._model_view(design_for(self.design_key))
        if view is not None:
            view.legs(positions, move_ms)

    def robot_measured(self, positions):
        """Joint angles read back from the servos, in model terms."""
        view = self._model_view(design_for(self.design_key))
        if view is not None:
            view.measured(positions)

    def handle_mouse(self, events):
        """The steering knob takes the drags that start on it. Elsewhere on the 3D view a drag turns it, scroll
        zooms, a double-click resets it."""
        if self._knob_shown:
            events = self.knob.handle_events(events, pygame.mouse.get_pressed()[0])
        else:
            self.knob.release()
        view = self.robot_view
        if view is None or self.active_preview != 'MODEL':
            self._drag = None
            return
        for event in events:
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1 and PICTURE.collidepoint(event.pos):
                now = pygame.time.get_ticks() / 1000.0
                if now - self._last_click < DOUBLE_CLICK_S:
                    view.reset_camera()
                self._last_click = now
                self._drag = event.pos
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                self._drag = None
            elif event.type == pygame.MOUSEMOTION and self._drag is not None:
                view.orbit(event.pos[0] - self._drag[0], event.pos[1] - self._drag[1])
                self._drag = event.pos
            elif event.type == pygame.MOUSEWHEEL and PICTURE.collidepoint(pygame.mouse.get_pos()):
                view.zoom(event.y)

    def close(self):
        if self.robot_view is not None:
            self.robot_view.close()
            self.robot_view = None

    def _standing_picture(self, design):
        """The per-leg standing picture, drawn once per design."""
        if design.key not in self._standing:
            self._standing[design.key] = make_preview('STANDING', design)
        return self._standing[design.key]

    def _text(self, surface, text, size, color, xy):
        surface.blit(self.fonts[size].render(text, True, color), xy)

    def _make_controls(self, joystick, mapping, design=None):
        panel = pygame.Surface((398, 564))
        panel.fill(eth.PANEL)
        self._text(panel, 'CONTROLS', 20, eth.ACCENT, (24, 24))
        self._text(panel, 'Joystick + keyboard' if joystick else 'Keyboard', 32, eth.TEXT_PRIMARY, (24, 53))
        walks = design is None or design.supports_gaits
        move = KEYBOARD_MAPPING['movement']
        keys = lambda names: '/'.join(pygame.key.name(move[n]).upper() for n in names)
        head_row = ('LEFT/RIGHT', 'Turn head')
        if not walks:
            # Gaits and the sit/greet poses were built for a single leg model;
            # legs whose hind pair differs get the per-leg stand-up, rearing (U)
            # and test trot, the head, and nothing single-model.
            rows = [(keys(('forward',)), 'Walk (selected gait)'), (keys(('backward',)), 'Walk backward'),
                    (keys(('left', 'right')), 'Turn on the spot'),
                    (keys(('forward_left', 'forward_right')), 'Curve left / right'), head_row]
            actions = [('stand', 'Stand up / lie down'), ('get_up', 'Get up after a fall'), ('rear', 'Rear up / lower'),
                       ('jump', 'Jump (P400)'), ('high_jump', 'High jump (P800)'),
                       ('imu_walk', '3D control: stick + IMU'),
                       ('switch_gait', 'Trots / learned gaits'),
                       ('centre_head', 'Centre head'),
                       ('swap_head', 'Swap head left/right'), ('change_legs', 'Change legs'),
                       ('battery', 'Battery level'), ('exit', 'Exit / release torque')]
        elif joystick:
            rows = [('Stick', 'Move / turn'), head_row]
        else:
            rows = [(keys(('forward', 'left', 'backward', 'right')), 'Move / turn'),
                    (keys(('forward_left', 'forward_right')), 'Forward with turn'), head_row]
        if walks:
            actions = [
                ('sit', 'Sit down / stand up'), ('rear', 'Rear up / lower'),
                ('switch_gait', 'Switch gait'), ('change_legs', 'Change legs'),
                ('reset', 'Reset gait'), ('greet', 'Greet'), ('jump', 'Jump'),
                ('battery', 'Battery level'), ('show_range', 'Show range'),
                ('record', 'Record movement'), ('centre_head', 'Centre head'),
                ('exit', 'Exit / release torque'),
            ]
        for action, description in actions:
            keyboard_only = ('sit', 'rear', 'exit', 'stand', 'get_up', 'centre_head', 'swap_head')
            if (joystick and action not in keyboard_only) and walks:
                button = (mapping or {}).get('actions', {}).get(action)
                if button is None:
                    continue
                key = f'Btn {button}'
            else:
                key = pygame.key.name(KEYBOARD_MAPPING['actions'][action]).upper()
                key = {'ESCAPE': 'ESC'}.get(key, key)
            rows.append((key, description))
        # Tighter rows when the list is long, so the last one clears the hint.
        pitch = min(32, (500 - 109) // max(1, len(rows) - 1))
        for index, (key, description) in enumerate(rows):
            y = 109 + index * pitch
            pose_row = description in ('Sit down / stand up', 'Rear up / lower', 'Stand up / lie down')
            color = eth.POSE_ACCENT if pose_row else eth.TEXT_SECONDARY
            pygame.draw.rect(panel, eth.CHIP, (20, y - 4, 115, min(29, pitch - 2)), border_radius=5)
            self._text(panel, key, 20, color, (29, y + 2))
            self._text(panel, description, 23, color, (147, y + 1))
        self._text(panel, 'Click this window to use keyboard controls.', 18, eth.TEXT_MUTED, (24, 537))
        return panel

    def draw(self, window, gait, pose, calibration=None, startup=None, head=None, trot=None, imu_walk=None):
        self._head(window, head, startup)
        self._trot = trot
        self._imu_walk = imu_walk
        self._knob_shown = False
        if startup is not None and startup.active:
            return self._draw_startup(window, startup)
        if calibration is not None and calibration.active:
            return self._draw_calibration(window, calibration)
        design = design_for(self.design_key)
        if not design.supports_gaits:
            return self._draw_stand_mode(window, design, pose, head)
        name = preview_key(gait, pose.active, pose.POSE_NAME)
        self.active_preview = name
        window.blit(self.controls, (20, 158))
        window.blit(self.previews[name], (440, 158))
        label = f'Return gait: {DESCRIPTIONS[gait][0]}' if pose.active else f'Selected gait: {DESCRIPTIONS[gait][0]}'
        self._text(window, label, 23, eth.TEXT_SECONDARY, (444, 652))
        # Selection chips are indicators, matching the P and G keyboard controls.
        for index, key in enumerate(DESCRIPTIONS):
            x, y = 440 + (index % 5) * 161, 680 + (index // 5) * 32
            selected = key == name
            # Solid ETH Blue (bronze for poses) carries white text when selected;
            # the ramp colour stays visible as an edge bar in both states.
            pygame.draw.rect(window, eth.CHIP_ACTIVE[key] if selected else eth.CHIP_DIM,
                             (x, y, 153, 26), border_radius=5)
            pygame.draw.rect(window, eth.GAIT_COLORS[key], (x, y, 4, 26),
                             border_top_left_radius=5, border_bottom_left_radius=5)
            self._text(window, DESCRIPTIONS[key][0], 20,
                       eth.TEXT_ON_ACCENT if selected else eth.TEXT_MUTED, (x + 14, y + 6))
        self._status(window, pose.label())

    def _make_startup_controls(self):
        """Until a design is chosen only these keys do anything."""
        panel = pygame.Surface((398, 564))
        panel.fill(eth.PANEL)
        self._text(panel, 'LEG DETECTION', 20, eth.ACCENT, (24, 24))
        self._text(panel, 'Before anything moves', 32, eth.TEXT_PRIMARY, (24, 53))
        rows = [('ENTER', 'Detect / use design'), ('M', 'Choose manually'),
                ('UP / DOWN', 'Pick a design'), ('R', 'Record these stops'),
                ('ESC', 'Stop sweep / exit')]
        for index, (key, description) in enumerate(rows):
            y = 109 + index * 32
            pygame.draw.rect(panel, eth.CHIP, (20, y - 4, 115, 29), border_radius=5)
            self._text(panel, key, 20, eth.TEXT_SECONDARY, (29, y + 2))
            self._text(panel, description, 23, eth.TEXT_SECONDARY, (147, y + 1))
        notes = ('No torque is applied until a design is', 'chosen. Q8 legs then go to their rest',
                 'pose; biomimetic legs stay released', 'until T stands the robot up.')
        for index, line in enumerate(notes):
            self._text(panel, line, 20, eth.TEXT_MUTED, (24, 290 + index * 22))
        return panel

    def _draw_startup(self, window, startup):
        self.active_preview = 'STARTUP'
        window.blit(self.startup_controls, (20, 158))
        window.blit(self.startup_view.render(startup), (440, 158))
        self._status(window, startup.label())

    def _head(self, window, head, startup):
        """Head angle and its limits, above the picture, outside the startup screens."""
        if head is None or (startup is not None and startup.active):
            return
        colour = eth.TEXT_SECONDARY if head.measured else eth.LOG_WARNING
        self._text(window, head.label(), 20, colour, (444, 128))

    def _draw_stand_mode(self, window, design, pose, head=None):
        self.active_preview = 'STANDING'
        window.blit(self.controls, (20, 158))
        view = self._model_view(design)
        if view is not None and head is not None:
            view.follow_head(head)
        frame = view.surface() if view is not None else None
        if getattr(pose, 'stage', None) == 'failed':
            diagnosis = pose.diagnosis
            card = (self.startup_view.render_card('STOPPED', diagnosis.title, diagnosis_body(diagnosis))
                    if diagnosis else
                    self.startup_view.render_card('STOPPED', 'Checking the servos',
                                                  f'{pose.error[0].upper()}{pose.error[1:]}. Reading '
                                                  'every servo back to find out why...'))
            window.blit(card, PICTURE.topleft)
        elif frame is not None:
            self.active_preview = 'MODEL'
            window.blit(frame, PICTURE.topleft)
            self._model_overlay(window, design, pose)
        else:
            window.blit(self._standing_picture(design), PICTURE.topleft)
        if getattr(pose, 'stage', None) != 'failed':
            self._draw_knob(window, pose)
        self._text(window, f'Fitted legs: {design.title}', 23, eth.TEXT_SECONDARY, (444, 652))
        trot = getattr(self, '_trot', None)
        walk = self._imu_walk
        if walk is not None and walk.engaged:
            note = (f'3D control: drag the steering knob (or push the stick) to walk and steer; '
                    f'{self._key("imu_walk")} stops.')
        elif trot is None:
            note = 'Front and hind legs follow their own models. No trot for these legs.'
        else:
            # While walking, the gait playing: the selected one forward,
            # the backward or turning trot otherwise.
            gait = trot.active
            spec = f'{gait.stride:g} mm stride, {gait.cycle_s:.2f} s cycle'
            if trot.direction in (None, 'f', 'b'):
                spec += f', ~{gait.speed:.0f} mm/s'
            if trot.walking:
                name = DIRECTION_NAMES[trot.direction]
                note = f'{gait.title.capitalize()}, {name}: {spec}. Release the keys to stop.'
            else:
                note = f'{gait.title.capitalize()} ({spec}). W/S walk, A/D turn, G switches gait.'
        self._text(window, note, 20, eth.TEXT_MUTED, (444, 684))
        self._status(window, pose.label())

    @staticmethod
    def _key(action):
        return pygame.key.name(KEYBOARD_MAPPING['actions'][action]).upper()

    def _draw_knob(self, window, pose):
        """The steering knob. Its handle shows the stick 3D control sends, whether the knob, the Xbox stick or the
        keys drive it."""
        self._knob_shown = True
        walk = self._imu_walk
        engaged = walk is not None and walk.engaged
        shown = walk.stick if engaged else (self.knob.value or (0.0, 0.0))
        self.knob.draw(window, shown, engaged, 'STEERING KNOB', self._knob_status(walk, pose), self.fonts)

    def _knob_status(self, walk, pose):
        start = self._key('imu_walk')
        if walk is None or not walk.engaged:
            if getattr(pose, 'stage', None) == 'standing':
                return f'{start}: start 3D control'
            return f'Stand up ({self._key("stand")}), then {start}'
        if not walk.wanted or walk.state == 'stopping':
            return 'Stopping...'
        if walk.state == 'off':
            return 'Starting...'
        status = walk.status or {}
        if status.get('needs_neutral'):
            return 'Centre it to walk'
        vx, wz = status.get('command', (0.0, 0.0))
        return f'{vx:+.2f} m/s  {wz:+.2f} rad/s'

    def _model_overlay(self, window, design, pose):
        """Labels over the 3D view, laid out like the schematic pictures."""
        x, y = PICTURE.topleft
        trot = getattr(self, '_trot', None)
        stage = getattr(pose, 'stage', None)
        if self._imu_walk is not None and self._imu_walk.engaged:
            title = '3D control'
        elif stage == 'standing' and trot is not None and trot.walking:
            title = WALKING_TITLES.get(trot.direction, f'{trot.profile.title.capitalize()}, forward')
        else:
            title = STAGE_TITLES.get(stage, 'Standing')
        self._text(window, 'MUJOCO MODEL', 18, eth.ACCENT, (x + 28, y + 23))
        self._text(window, title, 44, eth.TEXT_PRIMARY, (x + 28, y + 47))
        self._text(window, 'The simulation model from Fusion, in the pose last sent to the robot.',
                   23, eth.TEXT_SECONDARY, (x + 28, y + 95))
        self._text(window, design.title.upper() + ' LEG', 18, eth.TEXT_MUTED, (x + 628, y + 23))
        self._text(window, 'Drag to turn  /  scroll to zoom  /  double-click to reset', 18,
                   eth.TEXT_MUTED, (x + 28, y + PICTURE.height - 30))

    def _draw_calibration(self, window, calibration):
        self.active_preview = calibration.POSE_NAME
        window.blit(self.controls, (20, 158))
        window.blit(self.calibration_view.render(calibration), (440, 158))
        self._status(window, calibration.label())

    def _status(self, window, text):
        pygame.draw.rect(window, eth.STATUS_BAR, (0, 754, 1280, 46))
        self._text(window, text, 26, eth.TEXT_ON_ACCENT, (24, 767))

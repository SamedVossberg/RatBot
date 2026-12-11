"""The steering knob: an on-screen left stick for 3D control, dragged with the mouse instead of the Xbox stick.

Dragging the handle up walks forward, down walks backward, and sideways turns, exactly as the Xbox left stick does: the
knob gives the same raw (x right, y forward) in -1..1, inside the unit circle, and the robot applies its deadzone,
curve and slew limits to either (imu_walk.py). Letting go springs it back to the centre, so releasing the mouse stops
the robot just as releasing the stick does. While the mouse holds it, it overrides the stick and the keys.
"""

import math
import pygame
import eth_theme as eth

DEADZONE = 0.1          # per axis, firmware/ratbot_robot/include/joystickPolicy.h STICK[0]


class SteeringKnob:
    def __init__(self, centre, radius=60, handle=20):
        self.centre = centre
        self.radius = radius
        self.handle = handle
        self.held = False
        self._value = (0.0, 0.0)

    @property
    def value(self):
        """(x right, y forward), -1..1, while the mouse holds the knob; None otherwise."""
        return self._value if self.held else None

    def contains(self, pos):
        return math.dist(pos, self.centre) <= self.radius + self.handle

    def release(self):
        self.held, self._value = False, (0.0, 0.0)

    def handle_events(self, events, button_down):
        """Take the mouse events the knob uses and return the others. button_down: whether the left button is held
        now (pygame.mouse.get_pressed()[0]), so a release the window never saw lets go of the knob as well."""
        rest = []
        for event in events:
            if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1 and self.contains(event.pos):
                self.held = True
                self._follow(event.pos)
            elif event.type == pygame.MOUSEMOTION and self.held:
                self._follow(event.pos)
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1 and self.held:
                self.release()
            elif event.type == pygame.MOUSEWHEEL and self.contains(pygame.mouse.get_pos()):
                pass                    # not a zoom of the 3D view underneath
            else:
                if event.type == pygame.WINDOWFOCUSLOST:
                    self.release()
                rest.append(event)
        if not button_down:
            self.release()
        return rest

    def _follow(self, pos):
        dx, dy = (pos[0] - self.centre[0]) / self.radius, (self.centre[1] - pos[1]) / self.radius
        reach = math.hypot(dx, dy)
        if reach > 1.0:
            dx, dy = dx / reach, dy / reach
        self._value = (dx, dy)

    def draw(self, surface, shown, active, title, status, fonts):
        """The knob on a translucent card, its handle at shown (x, y). active: 3D control is running, so the knob
        steers the robot; otherwise it is drawn muted."""
        cx, cy = self.centre
        r, h = self.radius, self.handle
        card = pygame.Rect(0, 0, 2 * (r + h) + 50, 2 * (r + h) + 76)
        card.center = (cx, cy + 4)
        back = pygame.Surface(card.size, pygame.SRCALPHA)
        fill = pygame.Color(eth.PANEL)
        pygame.draw.rect(back, (fill.r, fill.g, fill.b, 225), back.get_rect(), border_radius=10)
        surface.blit(back, card.topleft)
        label = fonts[18].render(title, True, eth.ACCENT if active else eth.TEXT_MUTED)
        surface.blit(label, label.get_rect(midtop=(cx, card.top + 12)))

        pygame.draw.circle(surface, eth.CHIP_DIM, (cx, cy), r)
        pygame.draw.circle(surface, eth.PANEL_RULE, (cx, cy), r, 2)
        pygame.draw.line(surface, eth.GRID, (cx - r + 6, cy), (cx + r - 6, cy))
        pygame.draw.line(surface, eth.GRID, (cx, cy - r + 6), (cx, cy + r - 6))
        dead = round(DEADZONE * r)
        pygame.draw.rect(surface, eth.PANEL_RULE, (cx - dead, cy - dead, 2 * dead + 1, 2 * dead + 1), 1)
        for text, xy in (('fwd', (cx, cy - r + 14)), ('back', (cx, cy + r - 14))):
            mark = fonts[18].render(text, True, eth.TEXT_MUTED)
            surface.blit(mark, mark.get_rect(center=xy))

        x, y = shown
        knob = (round(cx + x * r), round(cy - y * r))
        if active:
            pygame.draw.line(surface, eth.ACCENT, (cx, cy), knob, 3)
        pygame.draw.circle(surface, eth.ACCENT_FILL if active else eth.CHIP, knob, h)
        pygame.draw.circle(surface, eth.TEXT_PRIMARY if self.held else eth.PANEL_RULE, knob, h, 2)

        line = fonts[20].render(status, True, eth.TEXT_SECONDARY if active else eth.TEXT_MUTED)
        surface.blit(line, line.get_rect(midbottom=(cx, card.bottom - 10)))

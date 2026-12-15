"""Sync marker (LED / buzzer) and PS4 teleop."""

from __future__ import annotations

import logging
import threading

from . import C
from .recorder import StreamWriter, now_ns

log = logging.getLogger(__name__)


class SyncMarker:
    """LED ``GPIO17`` (led1) and optional buzzer ``GPIO26``, for video/audio sync.

    Every change is logged in stream ``marker`` with the time *before* and
    *after* the GPIO write. Falls back to log-only when GPIO is unavailable.
    """

    def __init__(self, writer: StreamWriter, *, use_gpio: bool = True, beep: bool = False) -> None:
        self.w = writer
        self.led = self.buzzer = None
        if use_gpio:
            try:
                from gpiozero import LED, Buzzer  # type: ignore

                self.led = LED("GPIO17")
                if beep:
                    self.buzzer = Buzzer("GPIO26")
            except Exception as e:
                log.warning("GPIO marker unavailable (%s); logging only", e)
        self.state = False

    def set(self, on: bool, tag: str = "") -> None:
        t0 = now_ns()
        for dev in (self.led, self.buzzer):
            if dev is not None:
                dev.on() if on else dev.off()
        self.w.append(t0_ns=t0, t1_ns=now_ns(), on=bool(on), tag=tag)
        self.state = bool(on)

    def close(self) -> None:
        try:
            self.set(False, "close")
        finally:
            for dev in (self.led, self.buzzer):
                if dev is not None:
                    dev.close()


class Teleop:
    """PS4 pad: R2 throttle, L2 reverse, left stick X steering.

    X / cross     -> event ``mark`` and toggles the sync LED (annotate laps, crashes...)
    triangle      -> event ``lap``
    circle / R1   -> emergency stop latch (press again to release)
    """

    def __init__(self, event, marker: SyncMarker | None, max_speed: float, min_speed: float, max_steer: float,
                 interface: str = "/dev/input/js0") -> None:
        from pyPS4Controller.controller import Controller  # type: ignore

        outer = self
        self.speed = 0.0
        self.steer = 0.0
        self.estop = False
        self.event = event
        self.marker = marker

        def axis(v: int) -> float:  # -32767..32767 -> -1..1 with deadzone
            x = max(-1.0, min(1.0, v / 32767.0))
            return 0.0 if abs(x) < 0.08 else x

        class Pad(Controller):
            def on_R2_press(self, value):
                outer.speed = max(0.0, (value + 32767) / 65534.0) * max_speed

            def on_R2_release(self):
                outer.speed = 0.0

            def on_L2_press(self, value):
                outer.speed = max(0.0, (value + 32767) / 65534.0) * min_speed

            def on_L2_release(self):
                outer.speed = 0.0

            def on_L3_left(self, value):
                outer.steer = axis(value) * max_steer

            def on_L3_right(self, value):
                outer.steer = axis(value) * max_steer

            def on_L3_x_at_rest(self):
                outer.steer = 0.0

            def on_x_press(self):
                outer.event("mark", source="pad")
                if outer.marker:
                    outer.marker.set(not outer.marker.state, "pad")

            def on_triangle_press(self):
                outer.event("lap", source="pad")

            def on_circle_press(self):
                outer._toggle_estop()

            def on_R1_press(self):
                outer._toggle_estop()

            # silence unused axes
            def on_L3_up(self, value): pass
            def on_L3_down(self, value): pass
            def on_L3_y_at_rest(self): pass
            def on_R3_up(self, value): pass
            def on_R3_down(self, value): pass
            def on_R3_left(self, value): pass
            def on_R3_right(self, value): pass
            def on_R3_x_at_rest(self): pass
            def on_R3_y_at_rest(self): pass

        self.pad = Pad(interface=interface, connecting_using_ds4drv=False)
        threading.Thread(target=self.pad.listen, kwargs=dict(timeout=60), daemon=True, name="r2s-pad").start()

    def _toggle_estop(self) -> None:
        self.estop = not self.estop
        self.event("estop", on=self.estop, source="pad")

    def command(self) -> tuple[float, float]:
        if self.estop:
            return 0.0, 0.0
        return self.speed, self.steer

    def stop(self) -> None:
        self.pad.stop = True


DEFAULT_TELEOP_LIMITS = dict(max_speed=2000.0, min_speed=-1000.0, max_steer=float(C.MAX_ANGLE))

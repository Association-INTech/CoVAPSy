"""Assemble the hardware (or the simulated car) for one run, and the safety helpers."""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field

from . import C
from .fakes import FakeHokuyo, FakeSMBus, FakeWorld
from .i2c_link import I2CLink, open_bus
from .io_extras import SyncMarker
from .recorder import RunDir
from .scip import HokuyoReader, front_min_mm
from .sysinfo import SysMonitor

log = logging.getLogger(__name__)


@dataclass
class Rig:
    run: RunDir
    marker: SyncMarker
    sysmon: SysMonitor
    lidar: HokuyoReader | None = None
    i2c: I2CLink | None = None
    world: FakeWorld | None = None
    _fake_lidar: FakeHokuyo | None = None
    aborted: bool = False
    extra_closers: list = field(default_factory=list)

    # ------------------------------------------------------------------ commands
    def cmd(self, speed_mm_s: float, steer_deg: float, source: str = "proc") -> None:
        if self.i2c is None:
            raise RuntimeError("this procedure was built without I2C")
        self.i2c.set_command(speed_mm_s, steer_deg, source)

    def stop_car(self, why: str = "") -> None:
        if self.i2c is not None:
            self.i2c.set_command(0.0, 0.0, "stop")
        if why:
            self.run.event("stop", why=why)

    def hold(self, duration_s: float, speed: float, steer: float, *, guard_mm: float | None = None,
             tag: str = "", marker: bool | None = None, tick_s: float = 0.005) -> bool:
        """Command (speed, steer) for ``duration_s``. Returns False if a guard stopped the car.

        Guards (only while moving forward): front obstacle closer than ``guard_mm``,
        or lidar silent for > 0.2 s (Ethernet dropout -> we are blind -> stop).
        """
        self.run.event("phase", tag=tag, speed=speed, steer=steer, duration_s=duration_s)
        if marker is not None:
            self.marker.set(marker, tag)
        self.cmd(speed, steer)
        t_end = time.monotonic() + duration_s
        while time.monotonic() < t_end:
            if speed > 0 and self.lidar is not None:
                s = self.lidar.latest()
                if s is None or (time.monotonic_ns() - s.t_ns) > 200e6:
                    self.stop_car("lidar_stale")
                    self.aborted = True
                    return False
                if guard_mm is not None and front_min_mm(s.ranges) < guard_mm:
                    self.stop_car(f"front_guard<{guard_mm}mm")
                    self.aborted = True
                    return False
            time.sleep(tick_s)
        return True

    # ------------------------------------------------------------------ teardown
    def close(self) -> None:
        for fn in self.extra_closers:
            try:
                fn()
            except Exception as e:
                log.warning("closer failed: %s", e)
        if self.i2c is not None:
            self.i2c.stop()
        if self.lidar is not None:
            self.run.update_meta(lidar_stats=self.lidar.stats)
            self.lidar.stop()
        if self.i2c is not None:
            self.run.update_meta(i2c_stats=self.i2c.stats)
        if self._fake_lidar is not None:
            self._fake_lidar.close()
        self.sysmon.stop()
        self.marker.close()


def build_rig(run: RunDir, args, *, lidar: bool, i2c: bool, read_sleep_s: float | None = C.I2C_SLEEP_RECEIVED,
              write_sleep_s: float = 1e-3) -> Rig:
    dry = getattr(args, "dry_run", False)
    marker = SyncMarker(run.stream("marker", 200), use_gpio=not dry, beep=getattr(args, "beep", False))
    sysmon = SysMonitor(run.stream("sys", 200))
    sysmon.start()
    rig = Rig(run=run, marker=marker, sysmon=sysmon)
    try:
        if dry:
            rig.world = FakeWorld(seed=getattr(args, "seed", 0))
        if lidar:
            if dry:
                rig._fake_lidar = FakeHokuyo(rig.world)
                ip, port = "127.0.0.1", rig._fake_lidar.port
            else:
                ip, port = args.lidar_ip, args.lidar_port
            rig.lidar = HokuyoReader(ip, port, run.stream("lidar", 400), intensity=not args.no_intensity, event=run.event)
            rig.lidar.start()
            run.update_meta(lidar_info=rig.lidar.info, lidar_intensity=not args.no_intensity)
        if i2c:
            bus = FakeSMBus(rig.world) if dry else open_bus(1)
            rig.i2c = I2CLink(
                bus,
                run.stream("i2c_write", 4000),
                run.stream("i2c_read", 1000),
                run.stream("cmd", 500),
                write_sleep_s=write_sleep_s,
                read_sleep_s=read_sleep_s,
                event=run.event,
                steer_limit_deg=getattr(args, "steer_limit", C.MAX_ANGLE),
            )
            rig.i2c.start()
            run.update_meta(i2c_write_sleep_s=write_sleep_s, i2c_read_sleep_s=read_sleep_s)
    except BaseException:
        rig.close()
        raise
    return rig

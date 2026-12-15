"""One function per physical test. See PROTOCOL.md for the order and set-up.

Every procedure:
* creates one run directory (meta + events + streams),
* builds only the hardware it needs (``rig.build_rig``),
* always ends with the car commanded to (0, 0) (``try/finally`` + Arduino
  150 ms watchdog as a second line of defence),
* auto-analyses the run unless ``--no-analyze``.
"""

from __future__ import annotations

import math
import random
import sys
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from . import HL_ROOT, HL_SRC, C, load_driver_module
from .fakes import FakeWorld
from .recorder import RunDir, now_ns
from .rig import Rig, build_rig
from .scip import front_min_mm
from .sysinfo import cpu_stress, snapshot

FIRMWARE_FACTS = {
    "firmware": "low_level/src/Asserv2bazar/Asserv2bazar.ino",
    "servo_update_period_s": 0.005,
    "speed_pid_period_s": 0.020,
    "fork_edges_per_wheel_turn": 32,
    "wheel_travel_per_turn_mm": 79,
    "fork_speed_quantum_mm_s_per_sample": 79 / 32 / 0.020,
    "fork_moving_average_samples": 3,
    "fork_speed_signed": False,
    "steer_map": "map(deg, -30, 30, 1261us, 2501us)",
    "reverse_arm_sequence_s": [0.010, 0.150, 0.010],
    "watchdog_s": 0.150,
}


def _constants() -> dict:
    keys = ["MAX_ANGLE", "MAX_IA_SPEED", "BACKWARD_IA_SPEED", "I2C_SLEEP_RECEIVED", "I2C_SLEEP_ERROR_LOOP", "SLAVE_ADDRESS"]
    return {k: getattr(C, k, None) for k in keys}


def ask(args, msg: str) -> bool:
    """Interactive pause. Returns False if the user typed 'q' (skip)."""
    if args.yes:
        print(f"[auto] {msg}")
        return True
    ans = input(f"\n>>> {msg}\n    [Enter]=go  q=skip : ").strip().lower()
    return ans != "q"


def clap(rig: Rig, n: int = 3) -> None:
    """Triple LED flash (+beep): a clapperboard for slow-motion video sync."""
    for _ in range(n):
        rig.marker.set(True, "clap")
        time.sleep(0.12)
        rig.marker.set(False, "clap")
        time.sleep(0.12)


@contextmanager
def session(args, procedure: str, *, lidar: bool, i2c: bool, read_sleep_s=C.I2C_SLEEP_RECEIVED, write_sleep_s=1e-3,
            meta: dict | None = None):
    clean_args = {k: v for k, v in vars(args).items() if k != "func"}
    run = RunDir(args.out, procedure, args.label, meta={
        "args": clean_args,
        "notes": args.notes,
        "dry_run": args.dry_run,
        "sysinfo": snapshot(),
        "constants": _constants(),
        "firmware": FIRMWARE_FACTS,
        **(meta or {}),
    })
    print(f"[r2s] run dir: {run.path}")
    rig = None
    try:
        rig = build_rig(run, args, lidar=lidar, i2c=i2c, read_sleep_s=read_sleep_s, write_sleep_s=write_sleep_s)
        yield rig
    except KeyboardInterrupt:
        run.event("interrupted")
        print("\n[r2s] interrupted: car stopped, data kept")
    finally:
        if rig is not None:
            rig.close()
        run.update_meta(sysinfo_end=snapshot())
        run.close()
        args._last_run = run.path
        print(f"[r2s] saved: {run.path}")


def brake_stop(rig: Rig) -> None:
    """Active stop: a 170 ms negative command = the firmware's brake pulse (neutral/full-reverse/neutral),
    released before reverse would engage. Coasting from 2.5 m/s takes metres."""
    rig.run.event("brake_pulse")
    rig.cmd(-1000.0, 0.0, "brake")
    time.sleep(0.17)
    rig.cmd(0.0, 0.0, "brake")


def _guard(args, speed: float) -> float:
    # base margin + coasting/braking allowance proportional to speed
    return args.guard_mm + speed * args.guard_s


# =============================================================================== 0. sysinfo
def proc_sysinfo(args) -> None:
    with session(args, "sysinfo", lidar=False, i2c=False) as rig:
        import json

        print(json.dumps(rig.run.meta["sysinfo"], indent=2, default=str))


# =============================================================================== 1. inference / loop timing
def proc_inference(args) -> None:
    drv = load_driver_module()
    models_dir = Path(args.models_dir or C.MODEL_PATH)
    if not models_dir.exists():
        models_dir = HL_ROOT / "models"
    drv.MODEL_PATH = str(models_dir)  # Driver.load_model reads this module global
    names = args.models or sorted(p.name for p in models_dir.glob("*.onnx"))
    if not names:
        sys.exit(f"no .onnx in {models_dir}")
    with session(args, "inference", lidar=args.with_lidar, i2c=False, meta={"models_dir": str(models_dir)}) as rig:
        stop_stress = threading.Event()
        if args.stress:
            cpu_stress(args.stress, stop_stress)
            rig.extra_closers.append(stop_stress.set)
            rig.run.event("stress_on", procs=args.stress)
        bench = rig.run.stream("infer_bench", 4000)
        loop = rig.run.stream("loop", 4000)
        world = FakeWorld(seed=1)
        rng = np.random.default_rng(0)
        models_meta = {}
        for mi, name in enumerate(names):
            d = drv.Driver()
            try:
                d.load_model(name)
            except Exception as e:
                print(f"[inference] cannot load {name}: {e}")
                rig.run.event("model_load_error", model=name, error=repr(e))
                continue
            spec = d._model_specs
            sess = d.ai_session
            last_ort = [0]
            orig_run = sess.run

            def timed_run(*a, _orig=orig_run, **k):
                t0 = time.perf_counter_ns()
                r = _orig(*a, **k)
                last_ort[0] = time.perf_counter_ns() - t0
                return r

            sess.run = timed_run
            models_meta[name] = {
                "index": mi, "inputs": spec.inputs, "context_size": spec.context_size, "lidar_res": spec.lidar_res,
                "cam_res": spec.cam_res, "cam_shape": spec.cam_shape, "continuous": spec.continuous, "dt": spec.dt,
                "providers": sess.get_providers(),
            }
            print(f"[inference] {name}: inputs={spec.inputs} dt={spec.dt}")

            def inputs():
                scan = rig.lidar.latest() if rig.lidar else None
                if scan is not None:
                    r = scan.ranges.astype(np.int64)
                    r[r == 65533] = 0  # what drivers/lidar.py does; other error codes (<21) pass through as ~0 m
                else:
                    r = world.raycast_mm().astype(np.int64)
                cam = None
                if spec.needs_camera_2d:
                    h, w = spec.cam_shape
                    cam = rng.integers(0, 256, (h, w, 3), dtype=np.uint8)
                elif spec.needs_camera_1d:
                    cam = rng.choice(np.array([-1.0, 0.0, 1.0], np.float32), size=spec.cam_res)
                return scan, r, cam

            # --- pre-flight: a model the production Driver cannot feed (e.g. old 4D "input" exports)
            # must not kill the whole session; log it and move on to the next model.
            try:
                _, r, cam = inputs()
                d.step(r, cam)
            except Exception as e:
                print(f"[inference] {name}: SKIPPED, Driver.step failed: {e!r}")
                rig.run.event("model_step_error", model=name, error=repr(e))
                models_meta[name]["error"] = repr(e)
                continue
            # --- A: back-to-back micro-benchmark
            for _ in range(args.warmup):
                _, r, cam = inputs()
                d.step(r, cam)
            for i in range(args.n):
                _, r, cam = inputs()
                t0 = time.perf_counter_ns()
                d.step(r, cam)
                bench.append(model=mi, i=i, t_ns=now_ns(), step_ns=time.perf_counter_ns() - t0, ort_ns=last_ort[0])
            # --- B: the production loop (AIProgram.run scheduling) at the model's dt
            dt = spec.dt
            next_t = time.monotonic()
            t_end = next_t + args.loop_s
            while time.monotonic() < t_end:
                t_wake = now_ns()
                scan, r, cam = inputs()
                t0 = time.perf_counter_ns()
                steer, speed = d.step(r, cam)
                step_ns = time.perf_counter_ns() - t0
                loop.append(model=mi, t_sched_ns=int(next_t * 1e9), t_wake_ns=t_wake, t_done_ns=now_ns(), step_ns=step_ns,
                            ort_ns=last_ort[0], scan_seq=scan.seq if scan else -1, scan_t_ns=scan.t_ns if scan else -1,
                            out_steer=float(steer), out_speed=float(speed))
                next_t += dt
                sleep = next_t - time.monotonic()
                if sleep < 0:
                    next_t = time.monotonic()  # production behaviour: skip, no catch-up
                else:
                    time.sleep(sleep)
            print(f"[inference] {name}: done")
        rig.run.update_meta(models=models_meta, model_names=names)


# =============================================================================== 2. lidar static
def proc_lidar_static(args) -> None:
    meta = {"target": args.target, "truth_mm": args.truth_mm, "truth_beam_deg": args.truth_beam_deg,
            "incidence_deg": args.incidence_deg, "material": args.material}
    with session(args, "lidar_static", lidar=True, i2c=False, meta=meta) as rig:
        clap(rig, 1)
        t_end = time.monotonic() + args.duration
        last = time.monotonic()
        while time.monotonic() < t_end:
            time.sleep(0.2)
            if time.monotonic() - last > 2:
                last = time.monotonic()
                s = rig.lidar.latest()
                st = rig.lidar.stats
                print(f"  scans={st['scans']} bad={st['bad_blocks']} timeouts={st['timeouts']} "
                      f"front={s.ranges[540] if s else '-'} mm  left={time.monotonic() - t_end:+.0f}s")


# =============================================================================== 3. I2C timing sweep
def proc_i2c(args) -> None:
    if args.speed != 0 and not args.dry_run:
        if not ask(args, f"Car ON A STAND, wheels free? Motor will spin at {args.speed} mm/s"):
            return
    with session(args, "i2c", lidar=args.with_lidar, i2c=True, read_sleep_s=None) as rig:
        rig.cmd(args.speed, 0.0)
        time.sleep(1.0)
        for rs in args.read_sleeps:
            rig.i2c.set_read_sleep(rs)
            rig.run.event("phase", tag=f"read_sleep={rs}", read_sleep_s=rs, write_sleep_s=rig.i2c.write_sleep_s)
            print(f"  read_sleep={rs*1000:.0f} ms for {args.phase_s}s")
            time.sleep(args.phase_s)
        rig.i2c.set_read_sleep(C.I2C_SLEEP_RECEIVED)
        for ws in args.write_sleeps:
            rig.i2c.write_sleep_s = ws
            rig.run.event("phase", tag=f"write_sleep={ws}", read_sleep_s=C.I2C_SLEEP_RECEIVED, write_sleep_s=ws)
            print(f"  write_sleep={ws*1000:.0f} ms for {args.phase_s}s")
            time.sleep(args.phase_s)
        rig.i2c.write_sleep_s = 1e-3
        rig.cmd(0.0, 0.0)
        time.sleep(0.5)


# =============================================================================== 4. speed steps (+ coast / brake)
def proc_speed_step(args) -> None:
    with session(args, "speed_step", lidar=True, i2c=True, read_sleep_s=args.read_sleep) as rig:
        for v in args.speeds:
            for rep in range(args.repeats):
                if not ask(args, f"Place car facing the far wall (>= {(_guard(args, v) + v * args.step_s) / 1000 + 1:.1f} m free). "
                                 f"Step {v} mm/s, rep {rep + 1}/{args.repeats}, stop={args.stop}"):
                    continue
                if rig.world is not None:  # dry-run: put the fake car back at the start
                    with rig.world.lock:
                        rig.world.x, rig.world.y, rig.world.yaw = 1.0, 4.0, 0.0
                clap(rig)
                rig.hold(1.0, 0.0, 0.0, tag="pre", marker=False)
                ok = rig.hold(args.step_s, v, 0.0, guard_mm=_guard(args, v), tag=f"step:{v}", marker=True)
                rig.marker.set(False, "stop")
                if args.stop == "brake" or not ok:
                    brake_stop(rig)
                rig.hold(args.post_s, 0.0, 0.0, tag="post")


# =============================================================================== 5. steering steps
def proc_steer_step(args) -> None:
    speed = 0.0 if args.stand else args.speed
    where = "ON A STAND (wheels free), camera above the front wheels, LED in frame" if args.stand else \
        f"on the floor, >= 3 m free all around, car will drive at {speed} mm/s and turn"
    if not ask(args, f"Steering steps {where}"):
        return
    with session(args, "steer_step", lidar=True, i2c=True, read_sleep_s=args.read_sleep, meta={"stand": args.stand}) as rig:
        clap(rig)
        rig.hold(1.0 if args.stand else 2.0, speed, 0.0, tag="settle", guard_mm=_guard(args, speed))
        ok = True
        for a in args.angles:
            for sgn in (1, -1):
                for target in (sgn * a, 0.0):
                    ok = rig.hold(args.hold_s, speed, target, tag=f"steer:{target:+.1f}", marker=target != 0,
                                  guard_mm=_guard(args, speed))
                    if not ok:
                        break
                if not ok:
                    break
            if not ok:
                break
        if ok and args.stand and args.chirp_s > 0:
            rig.run.event("phase", tag="chirp", f0=0.3, f1=args.chirp_f1, amp=args.chirp_amp, duration_s=args.chirp_s)
            rig.marker.set(True, "chirp")
            t0 = time.monotonic()
            k = (args.chirp_f1 - 0.3) / args.chirp_s
            while (t := time.monotonic() - t0) < args.chirp_s:
                phase = 2 * math.pi * (0.3 * t + 0.5 * k * t * t)
                rig.cmd(0.0, args.chirp_amp * math.sin(phase), "chirp")
                time.sleep(0.005)
            rig.marker.set(False, "chirp")
        rig.marker.set(False, "end")
        if speed > 0:
            brake_stop(rig)
        rig.hold(1.0, 0.0, 0.0, tag="post")


# =============================================================================== 6. circles (steering gain / trim / understeer)
def proc_circle(args) -> None:
    with session(args, "circle", lidar=True, i2c=True, read_sleep_s=args.read_sleep) as rig:
        for v in args.speeds:
            for a in args.angles:
                dur = args.straight_s if a == 0 else args.duration
                if not ask(args, f"Circle: steer {a:+.1f} deg at {v} mm/s for {dur}s. Free disc of radius >= 2.5 m, "
                                 f"walls/objects visible within 8 m. (Optional: chalk the start point, tape the diameter)"):
                    continue
                if rig.world is not None:
                    with rig.world.lock:
                        rig.world.x, rig.world.y, rig.world.yaw = 6.0, 4.0, 0.0
                clap(rig)
                rig.hold(1.0, 0.0, a, tag="pre_steer")
                ok = rig.hold(dur, v, a, guard_mm=_guard(args, v), tag=f"circle:{a:+.1f}@{v}", marker=True)
                rig.marker.set(False, "stop")
                brake_stop(rig)
                rig.hold(1.0, 0.0, 0.0, tag="post")
                if not ok:
                    print("  guard stop: segment shortened (still usable if > 2 s)")


# =============================================================================== 7. reverse / brake
def proc_reverse(args) -> None:
    with session(args, "reverse", lidar=True, i2c=True, read_sleep_s=args.read_sleep) as rig:
        for rep in range(args.repeats):
            if not ask(args, f"Reverse test {rep + 1}/{args.repeats}: facing a wall >= 4 m ahead, >= 3 m FREE BEHIND "
                             "(lidar is blind backwards)"):
                continue
            if rig.world is not None:
                with rig.world.lock:
                    rig.world.x, rig.world.y, rig.world.yaw = 4.0, 4.0, 0.0
            clap(rig)
            rig.hold(1.0, 0.0, 0.0, tag="pre")
            # (a) forward -> direct negative command: brake + ESC arming + reverse
            rig.hold(args.forward_s, args.forward_speed, 0.0, guard_mm=_guard(args, args.forward_speed), tag="fwd", marker=True)
            rig.hold(args.reverse_s, -abs(args.reverse_speed), 0.0, tag="fwd_to_rev", marker=False)
            rig.hold(3.0, 0.0, 0.0, tag="rest")  # let it come to a full stop
            # (b) standstill -> reverse
            rig.hold(args.reverse_s, -abs(args.reverse_speed), 0.0, tag="stop_to_rev", marker=True)
            rig.marker.set(False, "end")
            rig.hold(1.5, 0.0, 0.0, tag="post")


# =============================================================================== 8. free driving log (teleop or AI)
def _camera_proxy(w: int, h: int):
    if str(HL_SRC) not in sys.path:
        sys.path.insert(0, str(HL_SRC))
    from programs.camera_proxy import CameraProxy  # noqa: imports drivers.camera (aiortc)

    return CameraProxy(whep_url=f"http://{C.CAMERA_SOCKET_ADRESS['IP']}:{C.CAMERA_SOCKET_ADRESS['PORT']}/cam/whep", w=w, h=h)


def _camera_logger(rig: Rig, cam, hz: float, gray: bool, stop: threading.Event) -> threading.Thread:
    w = rig.run.stream("camera", 200)

    def loop():
        last = None
        while not stop.is_set():
            img = cam.get_last_image()
            t = now_ns()
            if last is None or not np.array_equal(img, last):
                last = img
                w.append(t_ns=t, img=img.mean(axis=2).astype(np.uint8) if gray else img)
            stop.wait(1.0 / hz)

    th = threading.Thread(target=loop, daemon=True, name="r2s-cam")
    th.start()
    return th


def proc_drive(args) -> None:
    from .io_extras import Teleop

    with session(args, "drive", lidar=True, i2c=True, read_sleep_s=args.read_sleep,
                 meta={"model": args.model, "deadman": not args.no_deadman}) as rig:
        pad = None
        if not args.dry_run:
            try:
                pad = Teleop(rig.run.event, rig.marker, args.max_speed, args.min_speed, args.max_steer)
                rig.extra_closers.append(pad.stop)
            except Exception as e:
                print(f"[drive] no PS4 pad ({e})")
                if not args.model:
                    raise SystemExit("teleop drive needs the pad (/dev/input/js0)")
        stop = threading.Event()
        rig.extra_closers.append(stop.set)
        if args.camera:
            cam = _camera_proxy(args.camera_w, args.camera_h)
            rig.extra_closers.append(cam.stop)
            _camera_logger(rig, cam, args.camera_hz, gray=False, stop=stop)
        rig.sysmon.period_s = 1.0
        t_end = time.monotonic() + (args.duration or 1e9)
        print("[drive] recording. Ctrl+C to stop. Pad: X=mark  triangle=lap  circle/R1=estop")
        if args.model:
            _drive_ai(args, rig, pad, t_end)
        else:
            while time.monotonic() < t_end:
                sp, st = pad.command()
                rig.cmd(sp, st, "pad")
                time.sleep(0.01)


def _drive_ai(args, rig: Rig, pad, t_end: float) -> None:
    drv = load_driver_module()
    models_dir = Path(args.models_dir or C.MODEL_PATH)
    if not models_dir.exists():
        models_dir = HL_ROOT / "models"
    drv.MODEL_PATH = str(models_dir)
    d = drv.Driver()
    d.load_model(args.model)
    spec = d._model_specs
    if spec.needs_camera:
        raise SystemExit("camera models are not supported by the recorder AI loop (use a lidar-only model)")
    w = rig.run.stream("ai", 2000)
    next_t = time.monotonic()
    while time.monotonic() < t_end:
        t_wake = now_ns()
        scan = rig.lidar.latest()
        r = scan.ranges.astype(np.int64)
        r[r == 65533] = 0
        t0 = time.perf_counter_ns()
        steer, speed = d.step(r, None)
        step_ns = time.perf_counter_ns() - t0
        steer = float(np.clip(steer, -C.MAX_ANGLE, C.MAX_ANGLE))
        speed = float(np.clip(speed, -C.MAX_IA_SPEED, C.MAX_IA_SPEED))
        out_sp, out_st, src = speed, steer, "ai"
        if pad is not None:
            if pad.estop:
                out_sp, out_st, src = 0.0, 0.0, "estop"
            elif not args.no_deadman and pad.speed <= 0:
                out_sp, src = 0.0, "deadman"
        if args.guard_mm and out_sp > 0 and front_min_mm(scan.ranges) < args.guard_mm:
            out_sp, src = 0.0, "guard"
        rig.cmd(out_sp, out_st, src)
        w.append(t_sched_ns=int(next_t * 1e9), t_wake_ns=t_wake, t_done_ns=now_ns(), step_ns=step_ns, scan_seq=scan.seq,
                 scan_t_ns=scan.t_ns, ai_steer=steer, ai_speed=speed, cmd_steer=out_st, cmd_speed=out_sp, src=src)
        next_t += spec.dt
        sl = next_t - time.monotonic()
        if sl < 0:
            next_t = time.monotonic()
        else:
            time.sleep(sl)


# =============================================================================== 9. camera latency + colour snapshots
def proc_camera(args) -> None:
    with session(args, "camera", lidar=False, i2c=False, meta={"mode": args.mode}) as rig:
        cam = _camera_proxy(args.camera_w, args.camera_h)
        rig.extra_closers.append(cam.stop)
        stop = threading.Event()
        rig.extra_closers.append(stop.set)
        if args.mode == "latency":
            ask(args, "Point the camera at LED1 (GPIO17) from ~20 cm, room lights as during races")
            _camera_logger(rig, cam, 200.0, gray=True, stop=stop)
            t_end = time.monotonic() + args.duration
            on = False
            while time.monotonic() < t_end:
                on = not on
                rig.marker.set(on, "cam_latency")
                time.sleep(random.uniform(0.3, 0.6))  # jittered: avoids aliasing with the frame rate
        else:
            w = rig.run.stream("snap", 50)
            while True:
                label = input("label for this snapshot (e.g. green_wall_1m_neon), empty = quit: ").strip()
                if not label:
                    break
                imgs = []
                for _ in range(args.n_frames):
                    imgs.append(cam.get_last_image())
                    time.sleep(0.05)
                w.append(t_ns=now_ns(), label=label, img=np.stack(imgs))
                print(f"  saved {len(imgs)} frames '{label}'")

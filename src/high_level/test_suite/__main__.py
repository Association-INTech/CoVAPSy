"""CLI: ``python -m test_suite <command> [options]`` (run from ``src/high_level``).

Commands that touch the car need the production server STOPPED (it owns the
lidar TCP socket and the I2C bus). Add ``--dry-run`` to any of them to rehearse
on a laptop against the simulated car.
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path

from . import DEFAULT_OUT, C
from . import procedures as P


def _floats(s: str) -> list[float]:
    return [float(x) for x in s.split(",") if x.strip()]


def _common(p: argparse.ArgumentParser) -> None:
    g = p.add_argument_group("common")
    g.add_argument("--out", default=str(DEFAULT_OUT), help="runs root directory (default: %(default)s)")
    g.add_argument("--label", default="", help="free label appended to the run dir name")
    g.add_argument("--notes", default="", help="free text stored in meta.json (floor, battery, temperature...)")
    g.add_argument("--dry-run", action="store_true", help="use the simulated car (no hardware)")
    g.add_argument("--yes", action="store_true", help="no interactive prompts")
    g.add_argument("--no-analyze", action="store_true", help="skip the automatic analysis at the end")
    g.add_argument("--plots", action="store_true", help="also render plots in the auto-analysis (slow on the Pi)")
    g.add_argument("--lidar-ip", default=C.LIDAR_SOCKET_ADRESS["IP"])
    g.add_argument("--lidar-port", type=int, default=C.LIDAR_SOCKET_ADRESS["PORT"])
    g.add_argument("--no-intensity", action="store_true", help="MD instead of ME (no intensity, like production)")
    g.add_argument("--beep", action="store_true", help="buzzer on every marker change (audio sync for video)")
    g.add_argument("--steer-limit", type=float, default=C.MAX_ANGLE, help="clip steering commands to +-this (deg)")
    g.add_argument("--guard-mm", type=float, default=600.0, help="front guard base distance (mm)")
    g.add_argument("--guard-s", type=float, default=0.6, help="front guard extra distance per mm/s of speed (s)")
    g.add_argument("--wheelbase", type=float, default=0.257, help="wheelbase in m (MEASURE IT) for steering analysis")
    g.add_argument("--seed", type=int, default=0)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="python -m test_suite", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("sysinfo", help="Pi model, temperature, throttling, versions")
    _common(p)
    p.set_defaults(func=P.proc_sysinfo)

    p = sub.add_parser("inference", help="ONNX inference time + 25 ms loop jitter + scan age")
    _common(p)
    p.add_argument("--models", nargs="*", help="model file names (default: all .onnx in models dir)")
    p.add_argument("--models-dir", default=None, help=f"default {C.MODEL_PATH}")
    p.add_argument("--with-lidar", action="store_true", help="feed real scans (and measure scan age / duplicates)")
    p.add_argument("--stress", type=int, default=0, help="number of busy processes to emulate camera/backend load")
    p.add_argument("--warmup", type=int, default=50)
    p.add_argument("-n", type=int, default=1000, help="back-to-back iterations per model")
    p.add_argument("--loop-s", type=float, default=60.0, help="seconds of real-time loop per model")
    p.set_defaults(func=P.proc_inference)

    p = sub.add_parser("lidar-static", help="stationary lidar recording: noise, dropout, timing")
    _common(p)
    p.add_argument("--duration", type=float, default=60.0)
    p.add_argument("--target", default="", help="what is in front (e.g. 'green wall', 'floor sample', 'rear panel')")
    p.add_argument("--material", default="")
    p.add_argument("--truth-mm", type=float, default=None, help="tape-measured distance lidar-centre -> target")
    p.add_argument("--truth-beam-deg", type=float, default=0.0, help="beam angle of the measured target (0 = front)")
    p.add_argument("--incidence-deg", type=float, default=None, help="angle between beam and target normal")
    p.set_defaults(func=P.proc_lidar_static)

    p = sub.add_parser("i2c", help="I2C transaction timing, rates, errors, speed staleness (sweep)")
    _common(p)
    p.add_argument("--speed", type=float, default=0.0, help="constant speed command (mm/s); >0 needs the car ON A STAND")
    p.add_argument("--read-sleeps", type=_floats, default=[0.0, 0.005, 0.01, 0.02, 0.05, 0.1])
    p.add_argument("--write-sleeps", type=_floats, default=[0.0, 0.005, 0.025])
    p.add_argument("--phase-s", type=float, default=15.0)
    p.add_argument("--with-lidar", action="store_true", help="lidar running too (CPU/network load as in production)")
    p.set_defaults(func=P.proc_i2c)

    p = sub.add_parser("speed-step", help="speed steps on the floor: dead time, time constant, gain, fork scale, stop")
    _common(p)
    p.add_argument("--speeds", type=_floats, default=[500, 1000, 1500, 2000, 2500])
    p.add_argument("--repeats", type=int, default=2)
    p.add_argument("--step-s", type=float, default=2.0)
    p.add_argument("--post-s", type=float, default=2.0)
    p.add_argument("--stop", choices=["coast", "brake"], default="coast")
    p.add_argument("--read-sleep", type=float, default=0.005, help="fast fork polling for identification")
    p.set_defaults(func=P.proc_speed_step)

    p = sub.add_parser("steer-step", help="steering steps (on the floor at constant speed, or --stand for video)")
    _common(p)
    p.add_argument("--stand", action="store_true")
    p.add_argument("--speed", type=float, default=800.0)
    p.add_argument("--angles", type=_floats, default=[18.0, 9.0])
    p.add_argument("--hold-s", type=float, default=1.2)
    p.add_argument("--chirp-s", type=float, default=10.0, help="stand only: sine sweep duration (0 = off)")
    p.add_argument("--chirp-f1", type=float, default=5.0)
    p.add_argument("--chirp-amp", type=float, default=12.0)
    p.add_argument("--read-sleep", type=float, default=0.01)
    p.set_defaults(func=P.proc_steer_step)

    p = sub.add_parser("circle", help="constant steer + speed: steering gain, trim, sign, understeer, fork scale")
    _common(p)
    p.add_argument("--angles", type=_floats, default=[-18, -12, -6, 0, 6, 12, 18])
    p.add_argument("--speeds", type=_floats, default=[600, 1200])
    p.add_argument("--duration", type=float, default=7.0)
    p.add_argument("--straight-s", type=float, default=3.0)
    p.add_argument("--read-sleep", type=float, default=0.01)
    p.set_defaults(func=P.proc_circle)

    p = sub.add_parser("reverse", help="brake + ESC reverse arming + reverse speed")
    _common(p)
    p.add_argument("--forward-speed", type=float, default=1200.0)
    p.add_argument("--forward-s", type=float, default=1.2)
    p.add_argument("--reverse-speed", type=float, default=800.0)
    p.add_argument("--reverse-s", type=float, default=1.5)
    p.add_argument("--repeats", type=int, default=3)
    p.add_argument("--read-sleep", type=float, default=0.01)
    p.set_defaults(func=P.proc_reverse)

    p = sub.add_parser("drive", help="free driving log (PS4 teleop, or an ONNX model with PS4 deadman)")
    _common(p)
    p.add_argument("--model", default=None, help="lidar-only .onnx to drive with (else teleop)")
    p.add_argument("--models-dir", default=None)
    p.add_argument("--no-deadman", action="store_true", help="AI drives without holding R2")
    p.add_argument("--duration", type=float, default=0.0, help="0 = until Ctrl+C")
    p.add_argument("--read-sleep", type=float, default=0.01)
    p.add_argument("--max-speed", type=float, default=2000.0)
    p.add_argument("--min-speed", type=float, default=-1000.0)
    p.add_argument("--max-steer", type=float, default=float(C.MAX_ANGLE))
    p.add_argument("--camera", action="store_true", help="also log camera frames (needs the camera stream)")
    p.add_argument("--camera-hz", type=float, default=10.0)
    p.add_argument("--camera-w", type=int, default=200)
    p.add_argument("--camera-h", type=int, default=100)
    p.set_defaults(func=P.proc_drive)

    p = sub.add_parser("camera", help="camera latency (LED) or labelled colour snapshots")
    _common(p)
    p.add_argument("mode", choices=["latency", "snap"])
    p.add_argument("--duration", type=float, default=30.0)
    p.add_argument("--n-frames", type=int, default=10)
    p.add_argument("--camera-w", type=int, default=200)
    p.add_argument("--camera-h", type=int, default=100)
    p.set_defaults(func=P.proc_camera)

    p = sub.add_parser("analyze", help="(re)analyse runs (use on the laptop with --plots)")
    p.add_argument("runs", nargs="+")
    p.add_argument("--plots", action="store_true")
    p.add_argument("--no-odometry", action="store_true")
    p.add_argument("--wheelbase", type=float, default=0.257)
    p.set_defaults(func=None)

    p = sub.add_parser("export", help="aligned per-scan dataset (training / replay / SLAM)")
    p.add_argument("runs", nargs="+")
    p.add_argument("--odometry", action="store_true", help="add ICP lidar odometry columns")
    p.add_argument("--prod-read-period", type=float, default=C.I2C_SLEEP_RECEIVED,
                   help="also emit the fork speed as production would have seen it (s)")
    p.set_defaults(func=None)

    p = sub.add_parser("report", help="merge all analysed runs into real2sim_params.json")
    p.add_argument("root", nargs="?", default=str(DEFAULT_OUT))
    p.add_argument("--include-dry", action="store_true", help="also merge --dry-run runs (testing only)")
    p.set_defaults(func=None)
    return ap


def _print_summary(S: dict) -> None:
    txt = json.dumps(S, indent=1, default=str)
    print(txt if len(txt) < 6000 else txt[:6000] + "\n... (see analysis/summary.json)")


def main(argv=None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    args = build_parser().parse_args(argv)
    from . import analysis as A

    if args.cmd == "analyze":
        for r in args.runs:
            _print_summary(A.analyze(r, plots=args.plots, wheelbase_m=args.wheelbase, odometry=not args.no_odometry))
        return 0
    if args.cmd == "export":
        for r in args.runs:
            print(A.export_aligned(r, odometry=args.odometry, prod_read_period_s=args.prod_read_period))
        return 0
    if args.cmd == "report":
        _print_summary(A.report(args.root, include_dry=args.include_dry))
        return 0
    args.func(args)
    run = getattr(args, "_last_run", None)
    if run and not args.no_analyze:
        try:
            _print_summary(A.analyze(run, plots=args.plots, wheelbase_m=args.wheelbase))
        except Exception as e:  # never lose a run because the analysis crashed
            print(f"[r2s] analysis failed ({e!r}); data is safe, re-run: python -m test_suite analyze {run}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

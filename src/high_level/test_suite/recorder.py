"""Run directories and crash-safe, chunked stream recording.

Layout of one run::

    <out>/<YYYYmmdd-HHMMSS>_<procedure>[_<label>]/
        meta.json          args, sysinfo, constants, clock anchors, stream counts
        events.jsonl       phases, markers, notes (one JSON object per line, with t_ns)
        <stream>/chunk_00000.npz ...   one npz per chunk, all fields stacked on axis 0

Chunks are written by a background thread (atomic tmp+rename), every
``chunk_rows`` rows and at least every ``FLUSH_EVERY_S`` seconds, so a crash or a
pulled battery loses at most a few seconds of data.
"""

from __future__ import annotations

import datetime as _dt
import json
import os
import queue
import re
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

FLUSH_EVERY_S = 5.0


def now_ns() -> int:
    return time.monotonic_ns()


def _jsonable(o: Any):
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, Path):
        return str(o)
    return repr(o)


def dump_json(path: Path, obj: Any) -> None:
    tmp = Path(str(path) + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2, default=_jsonable))
    os.replace(tmp, path)


class _Flusher(threading.Thread):
    def __init__(self) -> None:
        super().__init__(daemon=True, name="r2s-flusher")
        self.q: queue.Queue = queue.Queue()
        self.errors: list[str] = []
        self.start()

    def submit(self, path: Path, rows: list[dict]) -> None:
        self.q.put((path, rows))

    def run(self) -> None:
        while True:
            item = self.q.get()
            if item is None:
                return
            path, rows = item
            try:
                keys = rows[0].keys()
                arrays = {k: np.asarray([r[k] for r in rows]) for k in keys}
                tmp = Path(str(path) + ".tmp")
                with open(tmp, "wb") as f:
                    np.savez_compressed(f, **arrays)
                os.replace(tmp, path)
            except Exception as e:  # never kill the recording because of one chunk
                self.errors.append(f"{path}: {e!r}")

    def close(self) -> None:
        self.q.put(None)
        self.join(timeout=60)


class StreamWriter:
    """Thread-safe append-only stream. All rows of a stream must have the same keys."""

    def __init__(self, root: Path, name: str, flusher: _Flusher, chunk_rows: int) -> None:
        self.dir = root / name
        self.dir.mkdir(parents=True, exist_ok=True)
        self.name = name
        self.chunk_rows = chunk_rows
        self.count = 0
        self._rows: list[dict] = []
        self._chunk = 0
        self._lock = threading.Lock()
        self._flusher = flusher
        self._last_flush = time.monotonic()

    def append(self, **fields: Any) -> None:
        with self._lock:
            self._rows.append(fields)
            self.count += 1
            if len(self._rows) >= self.chunk_rows or time.monotonic() - self._last_flush > FLUSH_EVERY_S:
                self._submit_locked()

    def _submit_locked(self) -> None:
        self._last_flush = time.monotonic()
        if not self._rows:
            return
        rows, self._rows = self._rows, []
        self._flusher.submit(self.dir / f"chunk_{self._chunk:05d}.npz", rows)
        self._chunk += 1

    def flush(self) -> None:
        with self._lock:
            self._submit_locked()


def _slug(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9._-]+", "-", s).strip("-")[:60]


class RunDir:
    def __init__(self, out_root: Path | str, procedure: str, label: str = "", meta: dict | None = None) -> None:
        stamp = _dt.datetime.now().strftime("%Y%m%d-%H%M%S")
        name = f"{stamp}_{procedure}" + (f"_{_slug(label)}" if label else "")
        self.path = Path(out_root).expanduser() / name
        i = 1
        while self.path.exists():
            self.path = Path(out_root).expanduser() / f"{name}-{i}"
            i += 1
        self.path.mkdir(parents=True)
        self._flusher = _Flusher()
        self._streams: dict[str, StreamWriter] = {}
        self._ev_lock = threading.Lock()
        self._events = open(self.path / "events.jsonl", "a", buffering=1)
        self.meta: dict[str, Any] = {
            "procedure": procedure,
            "label": label,
            "created": _dt.datetime.now().isoformat(timespec="seconds"),
            # anchors to convert monotonic_ns <-> wall clock (video files, phone clips)
            "clock_anchor": {"wall_ns": time.time_ns(), "mono_ns": time.monotonic_ns()},
        }
        self.meta.update(meta or {})
        self.write_meta()
        self.closed = False

    # -- streams -------------------------------------------------------------
    def stream(self, name: str, chunk_rows: int = 2000) -> StreamWriter:
        if name not in self._streams:
            self._streams[name] = StreamWriter(self.path, name, self._flusher, chunk_rows)
        return self._streams[name]

    # -- events --------------------------------------------------------------
    def event(self, kind: str, **fields: Any) -> None:
        rec = {"t_ns": now_ns(), "kind": kind, **fields}
        with self._ev_lock:
            if not self._events.closed:
                self._events.write(json.dumps(rec, default=_jsonable) + "\n")

    # -- meta ----------------------------------------------------------------
    def update_meta(self, **kw: Any) -> None:
        self.meta.update(kw)
        self.write_meta()

    def write_meta(self) -> None:
        dump_json(self.path / "meta.json", self.meta)

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        for s in self._streams.values():
            s.flush()
        self._flusher.close()
        self.meta["streams"] = {k: s.count for k, s in self._streams.items()}
        self.meta["flush_errors"] = self._flusher.errors
        self.meta["closed"] = _dt.datetime.now().isoformat(timespec="seconds")
        self.write_meta()
        with self._ev_lock:
            self._events.close()

    def __enter__(self) -> "RunDir":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

"""Run-tagged stage profiler shared by the relay server and the teleop.

Purpose: isolate *accumulating* bottlenecks (throughput that decays over
minutes — WS backpressure, event-loop starvation, memory growth, thermal
throttling) by emitting one aggregated JSONL record per interval, per
component, all tagged with the same run label so the three hops (Quest
browser → relay → teleop process) can be lined up on a common timeline.

Output: newline-delimited JSON in `{out_dir}/{ts}_{label}_{component}.jsonl`
PLUS spreadsheet-ready CSVs maintained automatically alongside it —
`{...}.csv` (one row per second of this process) and, on the relay,
`{...}_headset.csv` (one row per Quest report). No post-processing step:
the CSVs are rewritten every second and finalized at exit, so they are
ready to open the moment the run stops.

The FIRST line of the JSONL is a metadata header (`"type": "meta"`) with
the profile label, host, platform, git rev and any component-specific
context — every run is self-describing. Subsequent lines:

  {"type": "interval", "t": ..., "uptime_s": ...,
   "stages":   {name: {n, mean_ms, max_ms, min_ms}},   # timed code sections
   "gauges":   {name: {n, mean, max, min}},            # sampled values
   "counters": {name: int},                            # per-interval counts
   "system":   {rss_mb, cpu_pct, threads, gc, cpu_temp_c, cpu_freq_mhz}}
  {"type": "event",  "t": ..., "name": ..., **fields}  # discrete occurrences
  {"type": "client", "t": ..., "data": {...}}          # Quest-side perf_client
                                                       # reports (relay only)

`cpu_temp_c` / `cpu_freq_mhz` are read from /sys (Linux; a Raspberry Pi
under sustained H.264-encode load throttles on exactly the multi-minute
timescale we're chasing — a falling scaling_cur_freq with rising temp is
the smoking gun). They're silently absent on other platforms.

Disabled (no label) the profiler is a no-op: every method early-returns,
so call sites can be unconditional even in 200 Hz paths.

Analyze a run:
    python -m vr_teleop_kit.profiling profiles/*_mylabel_*.jsonl
prints a per-component drift table (first-30s mean vs last-30s mean) —
whatever metric moved is where the accumulation lives.
"""

from __future__ import annotations

import atexit
import csv
import gc
import json
import os
import platform
import socket
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from pathlib import Path

try:  # optional; /proc + resource fallbacks below
    import psutil
    _PROC = psutil.Process()
except Exception:  # pragma: no cover
    psutil = None
    _PROC = None

# Where profile files go when no explicit directory is configured. An
# absolute, predictable location (not CWD-relative) so runs started from
# systemd / different shells always land in the same place:
#   Linux/Pi:  /home/<user>/vr-teleop-profiles
#   Windows:   C:\Users\<user>\vr-teleop-profiles
DEFAULT_PROFILE_DIR = os.environ.get("VRTK_PROFILE_DIR") or str(
    Path.home() / "vr-teleop-profiles"
)

# On this (test) branch profiling defaults ON with this label so every
# teleop session produces CSVs with zero setup. Opt out with
# VRTK_PROFILE_LABEL="" (relay/teleop) or ?profile=off (web page).
AUTO_LABEL = "auto"


def _git_rev() -> str | None:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=Path(__file__).resolve().parent,
            stderr=subprocess.DEVNULL,
            timeout=2.0,
        ).decode().strip()
    except Exception:
        return None


def _read_sys_float(path: str, scale: float) -> float | None:
    """First float of a /sys file × scale, or None (non-Linux, no sensor)."""
    try:
        with open(path) as f:
            return float(f.read().split()[0]) * scale
    except Exception:
        return None


class _Agg:
    """count/mean/max/min aggregator for one metric within one interval."""

    __slots__ = ("n", "total", "mx", "mn")

    def __init__(self) -> None:
        self.n = 0
        self.total = 0.0
        self.mx = float("-inf")
        self.mn = float("inf")

    def push(self, v: float) -> None:
        self.n += 1
        self.total += v
        if v > self.mx:
            self.mx = v
        if v < self.mn:
            self.mn = v

    def summary(self, unit: str = "") -> dict:
        if self.n == 0:
            return {"n": 0}
        u = unit
        return {
            "n": self.n,
            f"mean{u}": round(self.total / self.n, 4),
            f"max{u}": round(self.mx, 4),
            f"min{u}": round(self.mn, 4),
        }


def _flatten(obj, out: dict, prefix: str = "") -> dict:
    """Flatten nested dicts/lists into dotted CSV column names."""
    for k, v in obj.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            _flatten(v, out, key + ".")
        elif isinstance(v, list):
            if v and all(isinstance(i, dict) for i in v):
                for i, item in enumerate(v):
                    _flatten(item, out, f"{key}.{i}.")
            else:
                out[key] = json.dumps(v)
        else:
            out[key] = v
    return out


# Rows kept in memory for column-set rewrites. New columns only appear in
# the first minutes of a run (first engage, first camera frame, …); past
# this cap we stop buffering and late-arriving columns are simply omitted
# from the CSV (they remain in the JSONL). Bounds memory and keeps the
# steady-state disk cost at one appended line per second — safe for a
# relay that runs on the Pi for days.
_CSV_MAX_REWRITE_ROWS = 7200  # 2 h at 1 Hz


class _CsvSink:
    """One CSV file, kept openable-in-Excel at all times: rows are appended
    line-by-line; the file is fully rewritten only when a new column
    appears (early in a run). Never raises into the caller."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self.cols: list[str] = []
        self._colset: set[str] = set()
        self._rows: list[dict] | None = []  # None once past the rewrite cap

    def add(self, row: dict) -> None:
        try:
            new_keys = [k for k in row if k not in self._colset]
            if self._rows is not None:
                self._rows.append(row)
                if len(self._rows) >= _CSV_MAX_REWRITE_ROWS:
                    self._rows = None  # stop buffering; append-only from here
            if new_keys and self._rows is not None:
                self.cols.extend(new_keys)
                self._colset.update(new_keys)
                with open(self.path, "w", newline="", encoding="utf-8") as f:
                    w = csv.DictWriter(f, fieldnames=self.cols, extrasaction="ignore")
                    w.writeheader()
                    w.writerows(self._rows)
            else:
                if not self.cols:  # first row ever, nothing buffered
                    self.cols = list(row)
                    self._colset = set(row)
                    with open(self.path, "w", newline="", encoding="utf-8") as f:
                        w = csv.DictWriter(f, fieldnames=self.cols)
                        w.writeheader()
                        w.writerow(row)
                    return
                with open(self.path, "a", newline="", encoding="utf-8") as f:
                    w = csv.DictWriter(f, fieldnames=self.cols, extrasaction="ignore")
                    w.writerow(row)
        except Exception:
            pass  # never let reporting take down the pipeline


class StageProfiler:
    """JSONL + CSV interval profiler. Enabled iff `label` is non-empty.

    Alongside the JSONL, two ready-to-open CSVs are maintained
    automatically (no post-processing step): `<name>.csv` with one row
    per second of this process's metrics, and — on the relay —
    `<name>_headset.csv` with one row per Quest perf_client report.
    Both are rewritten on every flush, so they're valid even if the
    process is killed, and finalized at exit via atexit.

    Thread-safe: stage/gauge/count may be called from any thread (LeRobot
    tick thread, WS reader thread, camera capture threads, asyncio loop).
    A daemon thread flushes one aggregated record per `interval_s`.
    """

    def __init__(
        self,
        component: str,
        label: str = "",
        out_dir: str | Path | None = None,
        meta: dict | None = None,
        interval_s: float = 1.0,
    ) -> None:
        self.enabled = bool(label)
        self.label = label
        self.component = component
        if not self.enabled:
            return
        out = Path(out_dir or DEFAULT_PROFILE_DIR)
        out.mkdir(parents=True, exist_ok=True)
        ts = time.strftime("%Y%m%d-%H%M%S")
        self.path = out / f"{ts}_{label}_{component}.jsonl"
        self.csv_path = out / f"{ts}_{label}_{component}.csv"
        self.headset_csv_path = out / f"{ts}_{label}_{component}_headset.csv"
        self._f = open(self.path, "a", buffering=1, encoding="utf-8")
        self._lock = threading.Lock()
        self._csv_lock = threading.Lock()
        self._csv = _CsvSink(self.csv_path)              # interval records
        self._headset_csv = _CsvSink(self.headset_csv_path)  # perf_client
        self._closed = False
        self._t0 = time.time()
        self._stages: dict[str, _Agg] = {}
        self._gauges: dict[str, _Agg] = {}
        self._counters: dict[str, float] = {}
        if _PROC is not None:
            _PROC.cpu_percent()  # prime the delta-based reading
        self._write({
            "type": "meta",
            "profile_label": label,
            "component": component,
            "started_at": self._t0,
            "started_at_iso": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "host": socket.gethostname(),
            "platform": platform.platform(),
            "python": sys.version.split()[0],
            "pid": os.getpid(),
            "git_rev": _git_rev(),
            "interval_s": interval_s,
            **(meta or {}),
        })
        self._interval_s = float(interval_s)
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._flush_loop, name=f"prof-{component}", daemon=True
        )
        self._thread.start()
        # Finalize files on ANY exit (Ctrl+C included) — the operator
        # should find the CSVs ready to open, no post-processing command.
        atexit.register(self.close)

    # ---------- recording API (all no-ops when disabled) ----------

    @contextmanager
    def stage(self, name: str):
        """Time a code section: `with prof.stage("ik_solve"): ...`"""
        if not self.enabled:
            yield
            return
        t0 = time.perf_counter()
        try:
            yield
        finally:
            self.add_stage_ms(name, (time.perf_counter() - t0) * 1e3)

    def add_stage_ms(self, name: str, ms: float) -> None:
        if not self.enabled:
            return
        with self._lock:
            agg = self._stages.get(name)
            if agg is None:
                agg = self._stages[name] = _Agg()
            agg.push(ms)

    def gauge(self, name: str, value: float) -> None:
        """Sample a level (queue depth, gap, buffer size)."""
        if not self.enabled:
            return
        with self._lock:
            agg = self._gauges.get(name)
            if agg is None:
                agg = self._gauges[name] = _Agg()
            agg.push(float(value))

    def count(self, name: str, n: float = 1) -> None:
        """Bump a per-interval counter (msgs, frames, bytes)."""
        if not self.enabled:
            return
        with self._lock:
            self._counters[name] = self._counters.get(name, 0) + n

    def event(self, name: str, **fields) -> None:
        """Write a discrete occurrence immediately (stall, slow send, …)."""
        if not self.enabled:
            return
        self._write({"type": "event", "t": time.time(),
                     "uptime_s": round(time.time() - self._t0, 3),
                     "name": name, **fields})

    def record(self, data: dict) -> None:
        """Persist an externally-produced report verbatim (e.g. the Quest
        browser's perf_client messages, which have no filesystem of their
        own — the relay writes them into its profile file). Also flattened
        into `<name>_headset.csv`, one row per report."""
        if not self.enabled:
            return
        uptime = round(time.time() - self._t0, 3)
        self._write({"type": "client", "t": time.time(),
                     "uptime_s": uptime, "data": data})
        row = _flatten(data, {"relay_uptime_s": uptime})
        with self._csv_lock:
            self._headset_csv.add(row)

    def close(self) -> None:
        if not self.enabled or self._closed:
            return
        self._closed = True
        self._stop.set()
        self._thread.join(timeout=2.0)
        self._flush()  # writes the final partial interval (JSONL + CSV row)
        try:
            self._f.close()
        except Exception:
            pass

    # ---------- internals ----------

    def _write(self, obj: dict) -> None:
        line = json.dumps(obj, separators=(",", ":"), default=str)
        with self._lock:
            try:
                self._f.write(line + "\n")
            except Exception:
                pass

    def _flush_loop(self) -> None:
        while not self._stop.wait(self._interval_s):
            self._flush()

    def _flush(self) -> None:
        with self._lock:
            stages = self._stages
            gauges = self._gauges
            counters = self._counters
            self._stages = {}
            self._gauges = {}
            self._counters = {}
        if not (stages or gauges or counters):
            return  # idle — don't write empty records
        rec = {
            "type": "interval",
            "t": round(time.time(), 3),
            "uptime_s": round(time.time() - self._t0, 3),
            "stages": {k: v.summary("_ms") for k, v in sorted(stages.items())},
            "gauges": {k: v.summary() for k, v in sorted(gauges.items())},
            "counters": {k: (round(v, 3) if isinstance(v, float) else v)
                         for k, v in sorted(counters.items())},
            "system": self._system_stats(),
        }
        self._write(rec)
        # Mirror into the CSV, one appended row per second (see _CsvSink —
        # the file on disk is always complete, crash or no crash).
        row = _flatten({k: v for k, v in rec.items() if k != "type"}, {})
        with self._csv_lock:
            self._csv.add(row)

    def _system_stats(self) -> dict:
        s: dict = {}
        if _PROC is not None:
            try:
                s["rss_mb"] = round(_PROC.memory_info().rss / 1e6, 1)
                s["cpu_pct"] = round(_PROC.cpu_percent(), 1)  # since last call
                s["threads"] = _PROC.num_threads()
            except Exception:
                pass
        else:
            try:  # unix fallback
                import resource
                ru = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
                # linux: KiB; macOS: bytes
                s["rss_mb"] = round(ru / (1024 if sys.platform != "darwin" else 1e6), 1)
            except Exception:
                pass
        s["gc"] = list(gc.get_count())
        # Pi / Linux thermals — throttle detection for the encode-heavy relay.
        temp = _read_sys_float("/sys/class/thermal/thermal_zone0/temp", 1e-3)
        if temp is not None:
            s["cpu_temp_c"] = round(temp, 1)
        freq = _read_sys_float(
            "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq", 1e-3
        )  # kHz -> MHz
        if freq is not None:
            s["cpu_freq_mhz"] = round(freq)
        return s


async def loop_lag_monitor(profiler: StageProfiler, period_s: float = 0.25) -> None:
    """Asyncio event-loop scheduling lag: sleep(period) and record the
    overshoot. On the relay this is THE metric for 'the aiortc H.264
    encode / a blocking handler is starving the message pump' — every WS
    relay hop and every camera frame shares this loop, so lag here delays
    all of them at once. Run as a task on the loop under test."""
    import asyncio

    while True:
        t0 = time.perf_counter()
        await asyncio.sleep(period_s)
        lag_ms = (time.perf_counter() - t0 - period_s) * 1e3
        profiler.gauge("loop_lag_ms", max(0.0, lag_ms))


# ---------- offline analysis: python -m vr_teleop_kit.profiling <files> ----------

def _drift_report(path: Path) -> None:
    """Compare early-run vs late-run means for every metric in one JSONL
    file. The degradation signature = whatever drifted."""
    meta: dict = {}
    intervals: list[dict] = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                rec = json.loads(line)
            except Exception:
                continue
            if rec.get("type") == "meta":
                meta = rec
            elif rec.get("type") == "interval":
                intervals.append(rec)
    if not intervals:
        print(f"{path}: no interval records")
        return
    span = intervals[-1]["uptime_s"] - intervals[0]["uptime_s"]
    head = [r for r in intervals if r["uptime_s"] <= intervals[0]["uptime_s"] + 30.0]
    tail = [r for r in intervals if r["uptime_s"] >= intervals[-1]["uptime_s"] - 30.0]

    def collect(rows: list[dict]) -> dict[str, list[float]]:
        out: dict[str, list[float]] = {}
        for r in rows:
            for k, v in (r.get("counters") or {}).items():
                out.setdefault(f"counter:{k}", []).append(float(v))
            for grp in ("stages", "gauges"):
                for k, s in (r.get(grp) or {}).items():
                    for key in ("mean_ms", "mean", "max_ms", "max"):
                        if key in s:
                            out.setdefault(f"{grp[:-1]}:{k}:{key}", []).append(float(s[key]))
            for k, v in (r.get("system") or {}).items():
                if isinstance(v, (int, float)):
                    out.setdefault(f"system:{k}", []).append(float(v))
        return out

    h, t = collect(head), collect(tail)
    label = meta.get("profile_label", "?")
    comp = meta.get("component", "?")
    print(f"\n=== {path.name}  [{label} / {comp}]  "
          f"{len(intervals)} intervals over {span:.0f}s ===")
    print(f"{'metric':52s} {'first30s':>12s} {'last30s':>12s} {'drift':>9s}")
    rows = []
    for k in sorted(set(h) | set(t)):
        hv = sum(h.get(k, [0])) / max(len(h.get(k, [1])), 1)
        tv = sum(t.get(k, [0])) / max(len(t.get(k, [1])), 1)
        if hv == 0 and tv == 0:
            continue
        ratio = (tv / hv) if hv else float("inf")
        rows.append((abs(ratio - 1.0), k, hv, tv, ratio))
    rows.sort(reverse=True)
    for _, k, hv, tv, ratio in rows:
        flag = " <<<" if (ratio > 1.5 or ratio < 0.67) else ""
        print(f"{k:52s} {hv:12.3f} {tv:12.3f} {ratio:8.2f}x{flag}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    for arg in sys.argv[1:]:
        _drift_report(Path(arg))

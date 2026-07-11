# Profiling the teleop pipeline

Instrumentation for isolating **accumulating** slowdowns — the
"starts at 12 fps, decays to 3 fps over ~2 minutes, arms grow erratic"
signature. Latency being *low but throughput collapsing over time* means
something is piling up: WS backpressure, event-loop starvation, memory
growth, or thermal throttling. This tooling measures every hop so the
pile-up can be localised instead of guessed at.

Three components, one run label, one timeline:

```
Quest browser ──xr_frame──► relay (Pi) ──xr_frame──► teleop process
  perf_client──►  (writes)   ◄──ik_state────────────  (publishes)
  ◄═ WebRTC video ═══════════
```

## Quick start — tag every hop with the SAME label

**On this branch profiling is ON by default** (label `auto`). Start the
relay and teleop exactly as you always do, open the usual page in the
headset, teleoperate. The files appear in **`~/vr-teleop-profiles/`** on
each machine that ran a process, updated live once per second:

```
~/vr-teleop-profiles/<ts>_auto_relay.csv           relay + network
~/vr-teleop-profiles/<ts>_auto_relay_headset.csv   the Quest's reports
~/vr-teleop-profiles/<ts>_auto_teleop.csv          IK / robot side
```

The CSVs open directly in Excel / Google Sheets — one row per second
(`uptime_s` column). Matching `.jsonl` files sit alongside for the
drift analyzer. One set of files per process start: restart the
relay/teleop to begin fresh files for a new experiment.

To *tag* a run instead of `auto` (recommended when comparing
experiments), use the same label on every hop:

```bash
vr-teleop-relay --profile-label run7-cams-off              # Pi / relay host
VRTK_PROFILE_LABEL=run7-cams-off python examples/teleop_bi_dk1.py
http://<host>:8443/?profile=run7-cams-off                  # Quest browser
```

To *disable*: `VRTK_PROFILE_LABEL=""` (relay/teleop) and `?profile=off`
(page). The headset has no filesystem — it ships 1 Hz `perf_client`
reports over the WS and the relay persists them (`*_relay_headset.csv`).

Every file starts with a `"type": "meta"` **metadata header**: profile
label, component, host, platform, git rev, pid, start time, plus
component context (camera list, robot key, ws_url, transport, user
agent). A run is fully identified by its files alone.

Reproduce a run's conditions from the header; compare runs by label.

## Analyzing

```bash
python -m vr_teleop_kit.profiling ~/vr-teleop-profiles/*_auto_*.jsonl
```

prints a per-component **drift table** — every metric's first-30 s mean
vs last-30 s mean, sorted by drift, `<<<` marking >1.5× movement. On a
decaying run, the metrics that drifted *are* the trail to the bottleneck.
The JSONL is trivially loadable into pandas for plots vs `uptime_s`.

## What is measured, per hop

### Quest browser (`perf_client` records inside the relay file)

| metric | meaning | if it degrades over time |
|---|---|---|
| `xr.fps` / `frame_dt_ms` | real rAF rate of the XR loop | Quest main thread is the bottleneck (or compositor throttling it) |
| `xr.stages.cam_render_ms` | camera quad pass incl. `gl.texImage2D` uploads | texture upload cost — heavy with 3 cams; scales with resolution |
| `xr.stages.pose_send_ms` | controller pose read + serialize + `ws.send` | serialization/main-thread congestion |
| `ws.buffered_bytes` | `ws.bufferedAmount` after each send | **uplink backpressure**: poses queueing in the browser → stale arms |
| `ws.ik_gap_ms` | ik_state inter-arrival | **downlink backpressure**: relay→Quest queueing, or main thread too busy to service `onmessage` |
| `ws.recv_by_type.ik_state` | msgs/s actually processed | should ≈ teleop `pub_tx`; a widening deficit = queue building somewhere |
| `ws.rtt_ms` | ping RTT under load (2 Hz, in-session) | the transport leg itself (USB vs Wi-Fi vs cloudflared tunnel) |
| `mem.used_mb` | JS heap | browser-side leak |
| `webrtc[]` per camera | `fps`, `bytes`, `jitter_buf_ms`, `decode_ms`, `dropped` | fps↓ **with** bytes↓ → upstream (encode/network); fps↓ with jitter_buf↑ → this device can't decode/present |

### Relay / Pi (`*_relay.jsonl`)

| metric | meaning | if it degrades over time |
|---|---|---|
| `gauges.loop_lag_ms` | asyncio scheduling overshoot | **the** whole-process health metric: encode or a slow handler starving the loop degrades cameras AND control at once |
| `stages.bc_ik_state` / `bc_xr_frame` | full broadcast fan-out time (awaits ALL clients) | head-of-line blocking: one slow consumer stalls the pump |
| `gauges.bc_send_ms`, `counters.slow_sends`, `slow_send` events (with peer) | per-client `await send` duration | **which client** isn't draining (peer is named in the event) |
| `gauges.xr_rx_gap_ms` | xr_frame inter-arrival at the relay | growing while Quest `sent_frames` flat → frames queueing in transit / in the relay loop |
| `counters.cam_<id>_capture` vs `cam_<id>_tx` | v4l2 capture fps vs frames handed to the encoder | capture flat + tx falling → encode/loop side, not the sensor |
| `gauges.cam_<id>_pull_gap_ms` | aiortc pull pacing (should ≈ 1000/fps) | direct cause of headset camera fps decay |
| `counters.cam_<id>_tx_starved` | encoder asked, no fresh frame | capture thread starved (CPU) |
| `system.cpu_temp_c`, `cpu_freq_mhz` | Pi thermals | **temp rising + freq dropping over ~2 min = thermal throttle. Prime suspect for this exact timeline.** |
| `system.rss_mb` | process memory | leak (buffered messages count here too) |

### Teleop process (`*_teleop.jsonl`)

| metric | meaning | if it degrades over time |
|---|---|---|
| `gauges.xr_gap_ms` | age of the freshest pose when `get_action` consumes it | the direct "arms delayed/erratic" number; >200 ms trips the stale gate |
| `counters.stale_ticks`, `stale_gate` events | control actually pausing | what the operator feels as freeze-then-jump |
| `gauges.xr_rx_gap_ms`, `counters.xr_rx` | pose pacing at the last hop | localises loss to the relay→teleop leg |
| `stages.ik_fk` / `ik_mapper` / `ik_solve` | per-stage IK cost | **flat = IK seed degradation ruled out** (they're fixed-size 3×3 solves; growth would implicate MuJoCo/solver state) |
| `stages.get_action` | whole tick | flat while the caller's loop slows → slowdown is outside this process |
| `gauges.pub_pending` | ik_state sends scheduled but not completed | **teleop-side backpressure**: coroutines + payloads accumulating on the same loop that receives xr_frames — self-reinforcing latency |
| `stages.ws_send` | actual WS send duration | transport/relay pushing back |
| `gauges.ik_pos_err_mm_*` | residual position error | IK health over the session |
| `system.rss_mb`, `gc` | memory / GC pressure | leak |

## Reading the degradation signature — ranked hypotheses

For "12→3 fps over ~2 min on BOTH camera and control, erratic arms,
latency initially fine":

1. **ik_state fan-out backpressure (most likely).** The teleop publishes
   `ik_state` at the `get_action` rate (200 Hz in the example loop). The
   relay's `_broadcast` awaits every client; the Quest browser must
   `JSON.parse` + handle 200 msg/s on its main thread while rendering XR.
   The moment it falls behind: relay `bc_send_ms`/`slow_sends` rise (peer
   = the Quest), `bc_ik_state` stalls the pump, `xr_frame` forwarding
   lags, teleop `xr_gap_ms` + `pub_pending` climb, stale gate trips —
   erratic arms, and camera signaling shares the same starved loop.
   *Confirm:* Quest `ik_gap_ms`↑ + relay `slow_sends`(Quest peer)↑ +
   teleop `pub_pending`↑ in lockstep.
   *Quick falsify:* run the teleop loop at 30 Hz — if degradation
   vanishes, this is it (fix: decimate/conflate ik_state publishing).

2. **Pi CPU saturation → thermal throttle.** aiortc software-encodes
   H.264 for every camera on the event loop; 3×640×480@30 saturates a Pi
   core, and Pis throttle on a minutes timescale — matching the 2-min
   decay exactly.
   *Confirm:* `cpu_temp_c`↑, `cpu_freq_mhz`↓, `loop_lag_ms`↑,
   `cam_*_pull_gap_ms`↑ together.
   *Quick falsify:* run with cameras disabled (master toggle off) — if
   everything stays at 30 fps, it's the encode budget.

3. **Quest main-thread overload.** Per-frame 3× full-res `texImage2D`
   plus 200 Hz message handling; rAF collapses.
   *Confirm:* `frame_dt_ms`↑ while relay `loop_lag_ms` and thermals stay
   flat; `cam_render_ms` dominating `frame_total_ms`.

4. **Memory leak.** Watch `rss_mb` (both Python processes) and
   `mem.used_mb` (browser) vs uptime. Note: hypotheses 1's queued
   messages *look like* a leak in RSS — check `pub_pending` first.

5. **IK seed degradation (least likely — instrumented to rule out).**
   `ik_fk`/`ik_solve` are fixed-cost damped-least-squares steps; if their
   means stay flat while fps collapses, the solver is exonerated.

## Suggested experiment matrix

One variable per run; label accordingly:

| label | change | discriminates |
|---|---|---|
| `base-usb-cams-on` | nothing | baseline decay curve |
| `usb-cams-off` | camera streaming toggle off | hypothesis 2 (encode/thermal) |
| `usb-cams-1` | single camera | encode budget scaling |
| `usb-30hz-loop` | teleop loop at 30 Hz | hypothesis 1 (ik_state flood) |
| `wifi-cams-on` | LAN instead of USB | transport leg (`rtt_ms`, `buffered_bytes`) |
| `tunnel-cams-off` | cloudflared ("cloud") | tunnel-leg backpressure |

Also useful alongside: `?latency=10` (existing latency mode) can be
combined with `?profile=...` — RTT then samples at 10 Hz.

## Overhead

Disabled (no label): every profiler call early-returns; two
`perf_counter()` calls per stage in the 200 Hz path (~100 ns). Enabled:
one aggregated JSONL line per second per component plus 1 Hz perf_client
messages (~1 KB/s) — negligible next to the 200 Hz ik_state stream it
measures.

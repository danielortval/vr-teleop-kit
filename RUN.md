# RUN.md — running the teleoperation toolkit

How to start each part of the stack and how the parts connect. For the
concepts behind them see [README.md](README.md); for YAM-specific notes
see [YAM_TELEOP.md](YAM_TELEOP.md).

## The parts

The toolkit is three cooperating processes plus the in-VR web page.
They are decoupled: the relay never parses joint data, so any number of
teleops and viewers can attach to the same relay at once.

| Part | Command | Role |
|---|---|---|
| **Relay + web page** | `vr-teleop-relay` | FastAPI server on `:8443`. Broadcasts pose/state messages between clients **and** serves the WebXR page. |
| **Teleop (sim)** | `python examples/pure_sim.py` | Runs the IK loop with no hardware, publishing `ik_state` back to the relay. |
| **Viewer** | `python tools/viewer_client.py` | MuJoCo window that renders one arm's `qpos` from the relay's `ik_state`. |
| **Web page** | *(served by the relay)* | Opened in the Quest browser at `http://localhost:8443/`. Streams controller poses; hosts the Start Teleop / settings UI. |

There is **no separate script for the web page** — the relay serves it
(`GET /` → `web/index.html`). Start the relay and the page is live.

Data flow:

```
Quest web page ──xr_frame──▶ relay ──xr_frame──▶ teleop (pure_sim)
                                          teleop ──ik_state──▶ relay ──ik_state──▶ viewer(s)
```

Both arms travel through the single relay: `xr_frame` carries both
controller poses, `ik_state` carries both `left_qpos` and `right_qpos`.
The relay and teleop are always bimanual; only the **viewer** is
per-arm (one window per arm).

## Prerequisites

Install the package with the relay and lerobot extras (this is what the
`.venv` in this checkout already has):

```bash
pip install -e ".[relay,lerobot]"     # or: uv pip install -e ".[relay,lerobot]"
```

Pick which arm to run:

- **YAM** — URDF is vendored in-repo, so nothing else is needed. Pass
  `--robot yam`.
- **DK1** — URDF is *not* vendored. Clone the
  [trlc-dk1](https://github.com/robot-learning-co/trlc-dk1) repo and
  point `DK1_URDF` at it:
  ```bash
  export DK1_URDF=/path/to/trlc-dk1/urdf/follower/TRLC-DK1-Follower.urdf
  ```
  `--robot dk1` is the default, so it can be omitted.

## Run it (no robot — sim only)

Three terminals. The examples below use YAM; drop `--robot yam` (and set
`DK1_URDF`) for DK1.

### 1. Relay + web page

```bash
vr-teleop-relay                       # binds 127.0.0.1:8443
```

Options: `--host` (default `127.0.0.1`; use `0.0.0.0` for LAN),
`--port` (default `8443`), `--ssl-keyfile` / `--ssl-certfile` (PEM paths
for LAN HTTPS — see the LAN section in [README.md](README.md)).

Verify it is serving:

```bash
curl -s -o /dev/null -w "HTTP %{http_code}\n" http://127.0.0.1:8443/   # → HTTP 200
```

### 2. Viewer — one window per arm

```bash
python tools/viewer_client.py --robot yam                # right arm (default)
python tools/viewer_client.py --robot yam --arm left     # second terminal: left arm
```

Run both commands (two terminals) to see **both** arms. The window opens
at the home pose and tracks `ik_state` as it arrives.

Options:
- `--arm {left,right}` — which arm's qpos to render (default `right`).
- `--robot {dk1,yam}` — which IK geometry to build (default `dk1`).
- `--url` — WebSocket URL (default `ws://127.0.0.1:8443/ws`; use
  `wss://<lan-ip>:8443/ws` for LAN).
- `--urdf` — explicit URDF path (default: the robot's URDF env var).
- `--from-id` — render only one teleop's stream when several publish at
  once.

Quit by closing the viewer window.

### 3. Teleop loop (sim)

```bash
python examples/pure_sim.py --robot yam
```

Options: `--robot {dk1,yam}`, `--ws-url` (default
`ws://127.0.0.1:8443/ws`), `--freq` (IK rate, default 200 Hz), `--id`
(teleop id stamped into `ik_state`; pair with the viewer's `--from-id`),
plus the shared IK-tuning flags (`--lam`, `--scale-translation`, … — run
`python examples/pure_sim.py --help` for the full list).

### 4. Drive it from the Quest

With the three processes up, the arms sit at home until controller poses
arrive. Over USB:

```bash
adb reverse tcp:8443 tcp:8443         # forward the Quest's localhost over the cable
# Quest browser → http://localhost:8443/ → Calibrate wrist → Start Teleop → squeeze a grip
```

The arm follows your hand while the grip is held; watch it move in the
viewer window(s). (LAN/HTTPS is the alternative to USB — see
[README.md](README.md).)

## Real hardware

`pure_sim.py` is the no-hardware teleop. For a physical bimanual rig,
run the follower-driving loop instead of `pure_sim.py` (keep the relay
and, optionally, the viewer):

- **DK1**: `python examples/teleop_bi_dk1.py` (needs the DK1 driver and
  arm ports — see [README.md](README.md)).
- **YAM**: no follower driver ships here; adapt `teleop_bi_dk1.py` by
  swapping in your YAM follower and passing `robot="yam"` — see
  [YAM_TELEOP.md](YAM_TELEOP.md).

## Smoke test (no headset, no viewer)

Drives the whole pipeline with a fake Quest client and asserts on the
resulting actions. Needs the relay running:

```bash
vr-teleop-relay                       # terminal 1
python tools/smoke_test.py            # terminal 2 (optional arg: ws://host:8443/ws)
```

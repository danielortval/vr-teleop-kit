# YAM support: what changed and how to run bimanual teleop

This repo started as a TRLC-DK1-only kit. It now also supports the
[i2rt YAM](https://github.com/i2rt-robotics/i2rt) arm, so a pair of YAM
arms can be VR-teleoperated the same way the DK1 pair is. This note
covers what changed, which files own it, and how to run it end-to-end.

## What changed, conceptually

Before: every IK-facing piece (`ik/model.py`, `ik/decoupled_ik.py`,
`lerobot/bi_quest_teleop.py`) hardcoded TRLC-DK1 geometry — body names,
tool/anchor offsets, the URDF env var, gripper qpos range.

After: that geometry was pulled into a single `RobotIKConfig` dataclass
(`src/vr_teleop_kit/ik/model.py`), with one instance per arm
(`DK1_CONFIG`, `YAM_CONFIG`) collected in `ROBOT_CONFIGS = {"dk1":
..., "yam": ...}`. Everything downstream — the MuJoCo model builder,
the IK solver, the teleop adapter, the CLIs — takes a `RobotIKConfig`
(or a `--robot {dk1,yam}` flag that resolves to one) instead of a
DK1-only code path. Adding a third arm means adding one more
`RobotIKConfig` entry, not touching the solver or teleop logic.

`BiQuestTeleoperatorConfig.robot` picks the config used for **both**
arms — a bimanual rig is homogeneous (two DK1s or two YAMs), so there's
one knob, not a left/right pair.

## Files modified

| File | Change |
|---|---|
| `src/vr_teleop_kit/ik/model.py` | Added `RobotIKConfig` dataclass, `YAM_CONFIG` (tool0/j4_anchor site placement transcribed from YAM's `yam_with_gripper.urdf`, gripper open/closed qpos + finger sign), `ROBOT_CONFIGS` registry. `build_model_with_tool0_site()` and `resolve_urdf_path()` now take a `robot_config` argument instead of assuming DK1. |
| `src/vr_teleop_kit/ik/decoupled_ik.py` | `DecoupledIKSolver.__init__` takes `robot_config: RobotIKConfig = DK1_CONFIG` and passes it through to `build_model_with_tool0_site`. Docstrings updated to describe a generic 6-DoF spherical-wrist arm rather than DK1 specifically. |
| `src/vr_teleop_kit/lerobot/bi_quest_teleop.py` | `BiQuestTeleoperatorConfig` gained a `robot: str = "dk1"` field, validated against `ROBOT_CONFIGS` in `__init__`. Both arm solvers are built with the resolved `RobotIKConfig`. The previously hardcoded `GRIPPER_QPOS_OPEN` / `GRIPPER_QPOS_CLOSED` module constants were removed in favor of `RobotIKConfig.gripper_qpos_open/closed/signs`, read per-robot at both gripper-update call sites. Also fixed `fk()` calls to slice `qpos[:ARM_DOFS]` (6 joints) instead of passing the full 8-slot array (6 joints + 2 gripper sliders), which would have been wrong for any config since `fk()` expects arm DoFs only. |
| `examples/pure_sim.py` | Added `--robot {dk1,yam}` CLI flag, threaded into `BiQuestTeleoperatorConfig(robot=...)`. |
| `tools/viewer_client.py` | Added `--robot` CLI flag (choices from `ROBOT_CONFIGS`), used to pick the `RobotIKConfig` passed to `build_model_with_tool0_site()`. |

No changes were needed in `core/` (pose mapping) or `relay/` (WebSocket
hub, WebXR page) — both were already robot-agnostic, which is what
made this a config addition rather than a rewrite.

## Running bimanual YAM teleoperation

Same pipeline as DK1 (relay → Quest → IK → arms), just pointed at YAM's
config and URDF:

```bash
# 1. Install (bare package + lerobot adapter; add [relay] too if you
#    also want to run vr-teleop-relay from this checkout).
pip install -e ".[relay,lerobot]"

# 2. Point at a YAM URDF (not vendored — see model.py's docstring for
#    where the arm kinematics + gripper URDF come from).
export YAM_URDF=/path/to/yam_description/urdf/yam_with_gripper.urdf

# 3. Relay + viewer + sim loop, three terminals, all told to use YAM:
vr-teleop-relay
python tools/viewer_client.py --robot yam
python examples/pure_sim.py --robot yam
# Quest browser -> http://localhost:8443/ (USB) -> Start Teleop
```

`pure_sim.py --robot yam` drives **both** the left and right IK
solvers as YAM (`BiQuestTeleoperator` always tracks both controllers;
`tools/viewer_client.py` renders one arm per instance — pass `--arm
left` for the other, or run a second instance).

For real bimanual YAM hardware, wire up a YAM equivalent of
`examples/teleop_bi_dk1.py`: swap `BiDK1Follower`/`DK1Follower` for
your YAM follower driver, and pass `robot="yam"` into
`BiQuestTeleoperatorConfig`. No YAM follower driver ships with this
repo (same as DK1's driver living in a separate
[trlc-dk1](https://github.com/robot-learning-co/trlc-dk1) repo) — the
teleop side (this repo) and the follower/driver side are decoupled by
design.

## Portability check

Verified with a synthetic 6-joint URDF matching YAM's `link_1..link_6`
body-name topology (no local paths or machine-specific state
involved):

- `build_model_with_tool0_site(urdf, YAM_CONFIG)` compiles a MuJoCo
  model with both `tool0` and `j4_anchor` sites attached at the
  expected bodies.
- `DecoupledIKSolver(robot_config=YAM_CONFIG)` runs FK and one IK
  solve step successfully.
- `BiQuestTeleoperator(BiQuestTeleoperatorConfig(robot="yam"))` builds
  both left and right YAM solvers and `get_action()` returns the
  expected `{left,right}_joint_{1..6}.pos` + `{left,right}_gripper.pos`
  schema.

All of `src/`, `examples/`, and `tools/` byte-compile and import
cleanly. The only external input either arm needs is its URDF path
(`DK1_URDF` / `YAM_URDF` env var, or `urdf_path=...` in config) — by
design not vendored in the repo, so nothing here depends on this
machine specifically; any computer with the package installed and an
env var pointed at a URDF will run the same way.

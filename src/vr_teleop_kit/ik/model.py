"""Mujoco model construction for supported arms (TRLC-DK1, YAM).

Loads a robot's URDF and decorates the resulting `MjSpec` with two named
sites that the IK pipeline needs:

  tool0      — the end-effector target, attached as a site on the arm's
               last link (position/orientation transcribed from that
               robot's gripper mount geometry).
  j4_anchor  — the position-task anchor used by the decoupled IK. Placed
               on the link upstream of joint 4 (→ wrist-invariant) and
               offset 10 cm past joint 4's pivot along the parent→child
               direction, to keep the anchor off the joint-1 axis at
               folded poses.

Per-robot geometry (which body the sites attach to, their offsets, the
URDF env var, the rest pose) lives in `RobotIKConfig` / `ROBOT_CONFIGS`
below — porting to a new arm means adding an entry there, not rewriting
the site-construction logic. See the README's "Adapting to a different
arm" section for how to derive a new entry's offsets from its URDF.

URDF provenance differs per robot (see docs/adr/0001-vendor-yam-urdf.md):
  DK1  — NOT vendored: clone https://github.com/robot-learning-co/trlc-dk1
         and point at `urdf/follower/TRLC-DK1-Follower.urdf`, via `DK1_URDF`.
  YAM  — vendored in-repo at URDF/yam_pro_urdf_with_linear_gripper/. This is
         the YAM Pro arm with a linear (parallel-jaw) two-finger gripper.
         `robot="yam"` uses it by default (no env var needed); `YAM_URDF` or
         an explicit path still override.

The IK math itself lives in decoupled_ik.py.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

# Environment variable consulted when no explicit URDF path is given.
DK1_URDF_ENV = "DK1_URDF"

# Repo root (…/vr-teleop-kit), used to locate vendored URDFs. This file is
# src/vr_teleop_kit/ik/model.py, so the root is four parents up.
REPO_ROOT = Path(__file__).resolve().parents[3]


@dataclass(frozen=True)
class RobotIKConfig:
    """Per-robot geometry needed to build the tool0 / j4_anchor sites."""

    urdf_env: str                  # env var consulted when no explicit path given
    # Vendored URDF shipped in-repo, used when neither an explicit path nor
    # the env var is set. None for robots whose URDF is not vendored (DK1).
    # See docs/adr/0001-vendor-yam-urdf.md.
    default_urdf: Path | None
    tool_parent_body: str          # body the tool0 site attaches to
    tool_offset_xyz: np.ndarray    # tool0 pos in the parent body's frame (m)
    tool_offset_quat: np.ndarray   # tool0 orientation, wxyz, in the parent body's frame
    anchor_parent_body: str        # body the j4_anchor site attaches to
    anchor_pos: np.ndarray         # j4_anchor pos in the parent body's frame (m)
    rest_qpos: np.ndarray          # default elbow-up-ish rest pose (rad), 6 joints
    # Sim-viewer gripper qpos slots (arm["qpos"][6:8] in bi_quest_teleop.py)
    # — cosmetic mirroring only, not read by the IK solver.
    gripper_qpos_open: float = 0.0    # qpos value at trigger=0 (fully open)
    gripper_qpos_closed: float = 0.0  # qpos value at trigger=1 (fully closed)
    gripper_qpos_signs: tuple[float, float] = (1.0, 1.0)  # (left, right) finger sign


def rpy_to_wxyz(rpy: np.ndarray) -> np.ndarray:
    r, p, y = rpy
    cr, sr = np.cos(r / 2), np.sin(r / 2)
    cp, sp = np.cos(p / 2), np.sin(p / 2)
    cy, sy = np.cos(y / 2), np.sin(y / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


# TRLC-DK1: URDF gripper_tool0 fixed-joint geometry, transcribed from the URDF.
# Re-attached as a site on link6-7 because the URDF importer collapses the
# fixed-joint gripper_tool0 child into its parent.
TOOL0_OFFSET_XYZ = np.array([0.158, 0.0, 0.0])
TOOL0_OFFSET_RPY = np.array([-np.pi / 2, 0.0, -np.pi / 2])

DEFAULT_Q_REST = np.array([0.0, np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0])

DK1_CONFIG = RobotIKConfig(
    urdf_env=DK1_URDF_ENV,
    default_urdf=None,  # DK1 URDF is not vendored — see ADR 0001
    tool_parent_body="link6-7",
    tool_offset_xyz=TOOL0_OFFSET_XYZ,
    tool_offset_quat=rpy_to_wxyz(TOOL0_OFFSET_RPY),
    anchor_parent_body="link3-4",
    anchor_pos=np.array([0.3412, 0.0, 0.0839]),
    rest_qpos=DEFAULT_Q_REST,
    gripper_qpos_open=0.001,
    gripper_qpos_closed=-0.045,
    gripper_qpos_signs=(1.0, 1.0),
)

# YAM Pro + linear (parallel-jaw) two-finger gripper, vendored in-repo at
# URDF/yam_pro_urdf_with_linear_gripper/ (see ADR 0001). This is the same
# i2rt YAM 6-DoF arm as before, but a different variant: bodies are named
# `base`/`link1..link5`/`gripper` (not `link_1..link_6`), and there is no
# `grasp_point` frame, so tool0 is composed here rather than read off the URDF.
#   tool0     — attached to `gripper`, offset 9.7 cm along the gripper's -z
#               (finger-extension) axis, i.e. the point between the fingertips;
#               finger origins sit at z=-0.0546 and the tips reach ~-0.10.
#               Quat (0,1,0,0) = π about x, flipping the gripper's inward -z
#               into an approach axis that points OUT (matches the old yam /
#               DK1 z-out convention so hand-roll maps to gripper-roll in the
#               same sense). Clutch-relative, so it's refinable at first teleop.
#   j4_anchor — on `link3`, 10 cm past joint4's pivot: joint4 origin in link3's
#               frame is (0.060,-0.245,-0.002), extended 0.1 m along that dir.
# Gripper: `joint7` (left) and `joint8` (right) are independent prismatic
# fingers, both range [-0.0475, 0] and both closing at -0.0475 (no URDF mimic),
# so open=0 / closed=-0.0475 and the sign pair is (1, 1) — unlike the old
# crank_4310 variant whose mimic multiplier forced (1, -1).
YAM_URDF_ENV = "YAM_URDF"
YAM_VENDORED_URDF = (
    REPO_ROOT
    / "URDF"
    / "yam_pro_urdf_with_linear_gripper"
    / "yam_pro_urdf_with_linear_gripper.urdf"
)

YAM_CONFIG = RobotIKConfig(
    urdf_env=YAM_URDF_ENV,
    default_urdf=YAM_VENDORED_URDF,
    tool_parent_body="gripper",
    tool_offset_xyz=np.array([0.0, 0.0, -0.097]),
    tool_offset_quat=np.array([0.0, 1.0, 0.0, 0.0]),
    anchor_parent_body="link3",
    anchor_pos=np.array([0.0838, -0.3421, -0.0029]),
    rest_qpos=np.array([0.0, np.pi / 2, np.pi / 2, 0.0, 0.0, 0.0]),
    gripper_qpos_open=0.0,
    gripper_qpos_closed=-0.0475,
    gripper_qpos_signs=(1.0, 1.0),
)

ROBOT_CONFIGS: dict[str, RobotIKConfig] = {
    "dk1": DK1_CONFIG,
    "yam": YAM_CONFIG,
}


def resolve_urdf_path(
    explicit: str | Path | None = None,
    robot_config: RobotIKConfig = DK1_CONFIG,
) -> Path:
    """Resolve the URDF path for `robot_config`: an explicit argument wins,
    then `robot_config.urdf_env`, then the vendored `robot_config.default_urdf`
    (if any). Raises with setup instructions when none is configured or the
    resolved file is missing."""
    raw = explicit or os.environ.get(robot_config.urdf_env) or robot_config.default_urdf
    if not raw:
        raise FileNotFoundError(
            f"No URDF configured. Pass urdf_path=... or set the "
            f"{robot_config.urdf_env} environment variable."
        )
    path = Path(raw).expanduser()
    if not path.exists():
        raise FileNotFoundError(f"URDF not found at {path}")
    return _sanitize_package_uris(path)


def _sanitize_package_uris(urdf_path: Path) -> Path:
    """Some URDFs (e.g. i2rt's YAM) reference meshes via ROS-style
    `package://assets/foo.stl` URIs, which MuJoCo's URDF importer doesn't
    resolve — and some ship a `<mesh>` reference for a file that was never
    committed (YAM's `link_6_visual/collision.stl` are absent upstream,
    even though links 1-5 have both). This strips `package://` prefixes
    (the referenced package root is just the URDF's own directory, an
    `assets/` folder next to the .urdf, so the bare relative path resolves
    the same way MuJoCo already resolves other relative mesh paths) and
    drops any `<visual>`/`<collision>` block whose mesh file doesn't
    actually exist, rather than hardcoding a per-robot exception — a
    missing mesh degrades to an invisible link, not a compile error. Only
    kinematics (joint tree, inertials) is needed for IK; cosmetic gaps are
    fine. No-op (returns the original path) when there's nothing to fix."""
    import xml.etree.ElementTree as ET

    tree = ET.parse(urdf_path)
    root = tree.getroot()
    changed = False
    for link in root.findall("link"):
        for tag in ("visual", "collision"):
            for elem in list(link.findall(tag)):
                mesh = elem.find("geometry/mesh")
                if mesh is None:
                    continue
                fname = mesh.get("filename", "")
                if fname.startswith("package://"):
                    fname = fname[len("package://"):]
                    mesh.set("filename", fname)
                    changed = True
                if not (urdf_path.parent / fname).exists():
                    link.remove(elem)
                    changed = True
    if not changed:
        return urdf_path
    # Write alongside the original so relative mesh paths still resolve;
    # NamedTemporaryFile avoids collisions between concurrent solvers
    # (e.g. bimanual left/right loading the same URDF at once).
    import tempfile
    fd = tempfile.NamedTemporaryFile(
        dir=urdf_path.parent, suffix=".urdf", delete=False
    )
    fd.close()
    tree.write(fd.name)
    return Path(fd.name)


def build_model_with_tool0_site(
    urdf_path: str | Path | None = None,
    robot_config: RobotIKConfig = DK1_CONFIG,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    spec = mujoco.MjSpec.from_file(str(resolve_urdf_path(urdf_path, robot_config)))
    tool_parent = spec.body(robot_config.tool_parent_body)
    if tool_parent is None:
        raise RuntimeError(f"{robot_config.tool_parent_body!r} body not found in URDF spec")
    tool_parent.add_site(
        name="tool0",
        pos=robot_config.tool_offset_xyz.tolist(),
        quat=robot_config.tool_offset_quat.tolist(),
    )
    # Position-task anchor: 10 cm past joint 4's pivot along the
    # anchor-parent -> joint4 direction. See RobotIKConfig docstrings above
    # for the per-robot derivation.
    anchor_parent = spec.body(robot_config.anchor_parent_body)
    if anchor_parent is None:
        raise RuntimeError(f"{robot_config.anchor_parent_body!r} body not found in URDF spec")
    anchor_parent.add_site(
        name="j4_anchor",
        pos=robot_config.anchor_pos.tolist(),
        size=[0.015, 0.0, 0.0],     # 1.5 cm sphere
        rgba=[1.0, 0.5, 0.0, 1.0],  # orange
    )
    model = spec.compile()
    return model, mujoco.MjData(model)

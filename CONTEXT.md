# vr-teleop-kit

WebXR (Meta Quest) teleoperation stack that maps a hand controller's pose
onto a 6-DoF manipulator via per-robot inverse kinematics. This document
fixes the shared vocabulary; it is not an API reference.

## Language

**Robot**:
A supported arm, selected at runtime by a string key (`robot="dk1"`,
`robot="yam"`) that picks a `RobotIKConfig` from `ROBOT_CONFIGS`. The key
selects IK geometry (end-effector point, wrist anchor, rest pose, gripper
mapping) — it does **not** change the action-dict schema, which is always
6 joint positions plus one gripper value per arm.

**DK1**:
The TRLC-DK1 follower arm. Its URDF is **not** vendored — resolved from the
`DK1_URDF` env var or an explicit path (cloned from the trlc-dk1 repo).

**YAM**:
The i2rt YAM 6-DoF arm. As of this change, `robot="yam"` means the **YAM
Pro with the linear (parallel-jaw) two-finger gripper** — the URDF vendored
in-repo at `URDF/yam_pro_urdf_with_linear_gripper/`. It supersedes the
earlier, unvendored crank_4310-gripper variant that the `yam` key used to
mean.
_Avoid_: "YAM Pro" as a distinct robot key — it is simply what `yam` now is.

**End-effector point** (`tool0`):
The controlled point of the gripper — the point between the fingertips.
Teleop translation drives it and rotation pivots about it.

**Vendored URDF**:
A robot's URDF committed into this repo (meshes included) so `robot=...`
works with zero external setup. Only YAM is vendored; DK1 is not (see
[ADR 0001](docs/adr/0001-vendor-yam-urdf.md)).

## Relationships

- A **Robot** key maps to exactly one `RobotIKConfig` and one **URDF**.
- A **URDF** is either **vendored** (YAM) or resolved from an env var (DK1).
- The same **action-dict schema** serves every **Robot**.

## Example dialogue

> **Dev:** "The teleop config says `robot="yam"` — does that still mean the
> crank_4310 gripper arm?"
> **Maintainer:** "No. `yam` now means the YAM Pro with the linear gripper,
> and its URDF is vendored in the repo. The old crank_4310 variant is
> retired — same key, different arm."

## Flagged ambiguities

- **"yam"** used to name the crank_4310-gripper YAM (unvendored, `link_6` /
  `grasp_point` frames). It now names the YAM Pro linear-gripper arm
  (vendored, `gripper` / `link3` frames, `joint7`/`joint8` fingers).
  Resolved: the key is reused, the old variant is dropped — there is no
  separate `yam_pro` key.

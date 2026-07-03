# Vendor the YAM URDF in-repo; keep DK1 external

The YAM Pro linear-gripper URDF is self-contained — arm, gripper, and all
meshes live in one folder — so we commit it under `URDF/` and make it the
default URDF for `robot="yam"`. This gives zero-setup, reproducible geometry:
`robot="yam"` works with no env var and everyone gets identical kinematics.
DK1 stays unvendored (resolved from `DK1_URDF`) because its URDF lives in the
separate trlc-dk1 repo we don't control and shouldn't fork.

This reverses the repo's original "URDFs are deliberately not vendored"
stance, which is why the two robots now differ: a reader seeing `yam`
vendored but `dk1` not should not "fix" the inconsistency — it is deliberate.

## Consequences

- Binary STL meshes enter git history (repo grows; the YAM assets are small).
- The vendored path is the lowest-priority fallback: an explicit `urdf_path`
  or the `YAM_URDF` env var still override it, so a local fork is easy.

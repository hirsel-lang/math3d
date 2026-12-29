# hirsel.ai/math3d

Deterministic single-precision (`f32`) 3D math, transforms, skeleton compatibility, and GPU buffer writers for Hirsel.

## Modules

- `math3d`: Core `f32` types (`Vec2`, `Vec3`, `Vec4`, `Quat`, `Mat4`, `Aabb`, `Capsule`, `Ray`, `Plane`, `Frustum`, and `CapsuleAabbHit`) and constants.
- `vec2`, `vec3`, `vec4`: Vector algebra with documented `float.mul_add` definitions.
- `quat`: Quaternion multiply, conjugate, normalize, inverse, axis-angle, vector rotation, `nlerp`, and `slerp`.
- `mat4`: Column-major 4×4 matrix operations, cofactor inverse, transpose, right-handed look-at, reversed-Z perspective projection, and batch point/direction transforms. `Mat4` stores four `Simd[f32, 4]` columns.
  `mat4.from_cols` takes four `Vec4` values, and the derived codec writes 64 column-major bytes.
- `skeleton`: Model matrices for a joint hierarchy. `build` checks once that parents precede children, `set_joint` fills a pose stored four joints at a time, and `local_to_model` composes any joint range into a caller-owned list without allocating. `write_affine_rows` packs the result as 3×4 rows.
- `transform` applies translation, unit rotation and scale to points. `compose` returns a matrix so that a rotated child under nonuniform parent scale keeps its shear.
- `spring` prepares a critically damped step from angular frequency in radians per second and elapsed seconds. Reuse it for scalar or vector positions and velocities with a fixed target.
- `pack`: Little-endian IEEE 754 `f32` writers and readers into/from `Bytes` for GPU vertex and uniform buffers.

Spatial queries, grids, BVHs, Hi-Z, and CPU occlusion live in the separate
[`hirsel.ai/spatial`](https://github.com/hirsel-lang/spatial) package.

## Animation and skinning

The standalone [`hirsel.ai/anim`](https://github.com/hirsel-lang/anim) package depends only on math3d. Build an
`anim.track` from strictly increasing nanosecond keys for one joint, choosing
`anim.Step` or `anim.Linear`. Combine tracks in any order with `anim.clip`.
Tracks hold their first and last values outside their key range. At the exact
clip end, `anim.Clamp` holds the end and `anim.Loop` returns to zero.

Sample into a reusable skeleton pose with `anim.sample`. Missing tracks use
the supplied rest pose. `anim.crossfade` and `anim.additive` modify the pose
in place with weights in [0, 1]. An empty mask affects every joint. Additive
layers use a reference pose and local rotation differences. `anim.root_motion`
returns the rigid displacement over a forward time interval in the starting
root frame, including all completed loops.

Use `anim.cursor(clip)` with `sample_with_cursor` for sequential playback.
Seeking or looping automatically finds the new interval. `anim.compress`
replaces tracks of three or more keys in place. Times remain exact. The
payload is 26 bytes per key plus 48 bytes per packed track for the translation
and scale ranges. `anim.payload_bytes` excludes container overhead.

Each translation and scale component rounds to the nearest of 65536 levels
within its track range, at most half a step (range / 131070) plus floating-point
rounding. Constant axes and both endpoints are exact. Smallest-three rotation
keys use 15 bits per retained coordinate. The largest component is recovered
from unit length. The sign follows the original arc through half turns.

Build a `skeleton.skin_palette` once with joint indices and inverse bind
matrices in mesh order. After `skeleton.local_to_model`, pass the model
matrices to `skeleton.skin_matrices`. Each output is the model matrix times
its inverse bind. Pack with `skeleton.write_affine_rows` into 48 bytes per
joint, three little-endian rows with translation in the last column.
Sampling, blending, root motion and skinning allocate no memory per frame.

New animation consumers should use `anim.skeleton`. Its value types forward to the
historical `math3d.skeleton` implementation while the active glTF consumer migrates.

## Determinism

All operations follow Hirsel SEM-2 (round-to-nearest-even, explicit `float.mul_add`, one canonical NaN) and SEM-11 (`Simd[f32, 4]`), producing bit-identical results across `x86_64` and `aarch64`.

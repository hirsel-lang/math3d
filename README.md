# hirsel.ai/math3d

Deterministic single-precision (`f32`) 3D math, geometric queries, spatial structures, and GPU buffer writers for Hirsel.

## Modules

- `math3d`: Core `f32` types (`Vec2`, `Vec3`, `Vec4`, `Quat`, `Mat4`, `Aabb`, `Capsule`, `Ray`, `Plane`, `Frustum`, `RayAabbHit`, `RayHit`, `BvhItem`, `CapsuleAabbHit`) and constants.
- `vec2`, `vec3`, `vec4`: Vector algebra with documented `float.mul_add` definitions.
- `quat`: Quaternion multiply, conjugate, normalize, inverse, axis-angle, vector rotation, `nlerp`, and `slerp`.
- `mat4`: Column-major 4×4 matrix operations, cofactor inverse, transpose, right-handed look-at, reversed-Z perspective projection, and batch point/direction transforms. `Mat4` stores four `Simd[f32, 4]` columns.
  `mat4.from_cols` takes four `Vec4` values, and the derived codec writes 64 column-major bytes.
- `skeleton`: Model matrices for a joint hierarchy. `build` checks once that parents precede children, `set_joint` fills a pose stored four joints at a time, and `local_to_model` composes any joint range into a caller-owned list without allocating. `write_affine_rows` packs the result as 3×4 rows.
- `transform` applies translation, unit rotation and scale to points. `compose` returns a matrix so that a rotated child under nonuniform parent scale keeps its shear.
- `spring` prepares a critically damped step from angular frequency in radians per second and elapsed seconds. Reuse it for scalar or vector positions and velocities with a fixed target.
- `query`: `Simd[f32, 4]` AABB overlap and branchless zero-dir-safe ray-AABB slab tests, exact ray-capsule intersection, closed-form piecewise-quadratic capsule-AABB distance/contact, and Gribb-Hartmann frustum plane extraction and culling.
- `grid`: 3D spatial hash grid (`insert`, `remove`, `query_aabb`) returning results in canonical ascending `id` order.
- `bvh`: Static 12-bin SAH BVH (`build`, `query_ray_closest`, `query_ray_all`, `query_aabb`) that tests four boxes at once, with canonical ordering and the same answers as testing every item.
- `occlusion`: Conservative occlusion culling on the CPU. `new` makes a reusable depth buffer. Each frame, `clear` it, draw solid shapes with `render_triangles` (`push_box` adds the sides of a box that face the eye), then ask `test_box` or `test_rect`. Only `Occluded` permits dropping a draw; an uncertain answer is `Visible`. Draw only what is solid at that moment. A port of Intel's Masked Software Occlusion Culling, under `LICENSE-MASKED-OCCLUSION`.
- `pack`: Little-endian IEEE 754 `f32` writers and readers into/from `Bytes` for GPU vertex and uniform buffers.

## Animation and skinning

The workspace member [hirsel.ai/anim](anim) depends only on math3d. Build an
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

Build a `skeleton.skin_palette` once with joint indices and inverse bind
matrices in mesh order. After `skeleton.local_to_model`, pass the model
matrices to `skeleton.skin_matrices`. Each output is the model matrix times
its inverse bind. Pack with `skeleton.write_affine_rows` into 48 bytes per
joint, three little-endian rows with translation in the last column.
Sampling, blending, root motion and skinning allocate no memory per frame.

## Determinism

All operations follow Hirsel SEM-2 (round-to-nearest-even, explicit `float.mul_add`, one canonical NaN) and SEM-11 (`Simd[f32, 4]`), producing bit-identical results across `x86_64` and `aarch64`.

## Working range

Queries and `mat4.inverse` work in `f32` products of coordinates. `limits_laws.hirsel`
checks them against exact rational arithmetic, degenerate shapes included, with
coordinates scaled by up to 2^20 either way. `ray_capsule`, the capsule-box queries and
`mat4.inverse` are also checked up to 2^100 either way: where `f32` products would leave
their range, these recompute in `f64`, which is slower. The other queries do not.
A ray through a capsule of radius zero hits only if every rounding falls its way.

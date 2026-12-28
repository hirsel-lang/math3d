# hirsel.ai/math3d

Deterministic single-precision (`f32`) 3D math, geometric queries, spatial structures, and GPU buffer writers for Hirsel.

## Modules

- `math3d`: Core `f32` types (`Vec2`, `Vec3`, `Vec4`, `Quat`, `Mat4`, `Aabb`, `Capsule`, `Ray`, `Plane`, `Frustum`, `RayAabbHit`, `RayHit`, `BvhItem`, `CapsuleAabbHit`) and constants.
- `vec2`, `vec3`, `vec4`: Vector algebra with documented `float.mul_add` definitions.
- `quat`: Quaternion multiply, conjugate, normalize, inverse, axis-angle, vector rotation, `nlerp`, and `slerp`.
- `mat4`: Column-major 4×4 matrix operations, cofactor inverse, transpose, right-handed look-at, reversed-Z perspective projection, and batch point/direction transforms. `Mat4` stores four `Simd[f32, 4]` columns.
  `mat4.from_cols` takes four `Vec4` values, and the derived codec writes 64 column-major bytes.
- `skeleton`: Model matrices for a joint hierarchy. `build` checks once that parents precede children, `set_joint` fills a pose stored four joints at a time, and `local_to_model` composes any joint range into a caller-owned list without allocating. `write_affine_rows` packs the result as 3×4 rows.
- `query`: `Simd[f32, 4]` AABB overlap and branchless zero-dir-safe ray-AABB slab tests, exact ray-capsule intersection, closed-form piecewise-quadratic capsule-AABB distance/contact, and Gribb-Hartmann frustum plane extraction and culling.
- `grid`: 3D spatial hash grid (`insert`, `remove`, `query_aabb`) returning results in canonical ascending `id` order.
- `bvh`: Static 12-bin SAH BVH (`build`, `query_ray_closest`, `query_ray_all`, `query_aabb`) that tests four boxes at once, with canonical ordering and the same answers as testing every item.
- `occlusion`: Conservative occlusion culling on the CPU. `new` makes a reusable depth buffer. Each frame, `clear` it, draw solid shapes with `render_triangles` (`push_box` adds the sides of a box that face the eye), then ask `test_box` or `test_rect`. Only `Occluded` permits dropping a draw; an uncertain answer is `Visible`. Draw only what is solid at that moment. A port of Intel's Masked Software Occlusion Culling, under `LICENSE-MASKED-OCCLUSION`.
- `pack`: Little-endian IEEE 754 `f32` writers and readers into/from `Bytes` for GPU vertex and uniform buffers.

## Determinism

All operations follow Hirsel SEM-2 (round-to-nearest-even, explicit `float.mul_add`, one canonical NaN) and SEM-11 (`Simd[f32, 4]`), producing bit-identical results across `x86_64` and `aarch64`.

## Working range

Queries and `mat4.inverse` work in `f32` products of coordinates. `limits_laws.hirsel`
checks them against exact rational arithmetic, degenerate shapes included, with
coordinates scaled by up to 2^20 either way. `ray_capsule`, the capsule-box queries and
`mat4.inverse` are also checked up to 2^100 either way: where `f32` products would leave
their range, these recompute in `f64`, which is slower. The other queries do not.
A ray through a capsule of radius zero hits only if every rounding falls its way.

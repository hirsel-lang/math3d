# hirsel.ai/math3d

Deterministic single-precision (`f32`) 3D math, geometric queries, spatial structures, and GPU buffer writers for Hirsel.

## Modules

- `math3d`: Core `f32` types (`Vec2`, `Vec3`, `Vec4`, `Quat`, `Mat4`, `Aabb`, `Capsule`, `Ray`, `Plane`, `Frustum`, `RayAabbHit`, `RayHit`, `BvhItem`, `CapsuleAabbHit`) and constants.
- `vec2`, `vec3`, `vec4`: Vector algebra with documented `float.mul_add` definitions.
- `quat`: Quaternion multiply, conjugate, normalize, inverse, axis-angle, vector rotation, `nlerp`, and `slerp`.
- `mat4`: Column-major 4×4 matrix operations, cofactor inverse, transpose, right-handed look-at, reversed-Z perspective projection, and batch point/direction transforms. `Mat4` stores four `Simd[f32, 4]` columns.
  `mat4.from_cols` takes four `Vec4` values, and the derived codec writes 64 column-major bytes.
- `query`: `Simd[f32, 4]` AABB overlap and branchless zero-dir-safe ray-AABB slab tests, exact ray-capsule intersection, closed-form piecewise-quadratic capsule-AABB distance/contact, and Gribb-Hartmann frustum plane extraction and culling.
- `grid`: 3D spatial hash grid (`insert`, `remove`, `query_aabb`) returning results in canonical ascending `id` order.
- `bvh`: Static 12-bin SAH BVH (`build`, `query_ray_closest`, `query_ray_all`, `query_aabb`) with local `Simd[f32, 4]` node tests and canonical ordering.
- `pack`: Little-endian IEEE 754 `f32` writers and readers into/from `Bytes` for GPU vertex and uniform buffers.

## Determinism

All operations follow Hirsel SEM-2 (round-to-nearest-even, explicit `float.mul_add`, one canonical NaN) and SEM-11 (`Simd[f32, 4]`), producing bit-identical results across `x86_64` and `aarch64`.

## Working range

Queries and `mat4.inverse` work in `f32` products of coordinates. `limits_laws.hirsel`
checks them against exact rational arithmetic, degenerate shapes included, with
coordinates scaled by up to 2^20 either way. Far outside that range the products leave
`f32`: `ray_capsule` misses once coordinates times direction fall below about 2^-70 or
exceed about 2^60, and `mat4.inverse` returns `None` when the determinant does the same.
A ray through a capsule of radius zero hits only if every rounding falls its way.

# hirsel.ai/math3d

Deterministic single-precision (`f32`) 3D math and little-endian GPU buffer
writers for Hirsel.

## Modules

- `math3d` exposes `Vec2`, `Vec3`, `Vec4`, `Quat`, `Mat4`, `Aabb`, `Capsule`, `Ray`, `Plane`, `Frustum`, and `CapsuleAabbHit` types and constants.
- `vec2`, `vec3`, and `vec4` provide vector algebra with documented `float.mul_add` definitions.
- `quat` provides quaternion multiplication, conjugation, normalization, inverse, axis-angle construction, vector rotation, `nlerp`, and `slerp`.
- `mat4` provides column-major 4x4 operations, cofactor inverse, transpose, right-handed look-at, reversed-Z perspective projection, and batch point/direction transforms. `Mat4` stores four `Simd[f32, 4]` columns.
- `transform` composes translation, unit rotation and scale while preserving parent-scale shear.
- `spring` prepares critically damped scalar and vector steps from angular frequency and elapsed seconds.
- `pack` writes and reads little-endian IEEE-754 `f32` values for GPU vertex and uniform buffers.

Spatial queries, grids, BVHs, Hi-Z, and CPU occlusion live in the separate
[`hirsel.ai/spatial`](https://github.com/hirsel-lang/spatial) package. Skeletal
hierarchies, skin palettes and animation tracks live in
[`hirsel.ai/anim`](https://github.com/hirsel-lang/anim).

## Determinism

All operations follow Hirsel SEM-2 (round-to-nearest-even, explicit
`float.mul_add`, one canonical NaN) and SEM-11 (`Simd[f32, 4]`), producing
bit-identical results across `x86_64` and `aarch64`.

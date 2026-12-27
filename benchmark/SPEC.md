# Topple v1 — public specification

## Experience

Simulate the provided 30 separate, freely moving cuboid blocks arranged as a
ten-layer tower, with three blocks per layer and alternating 90-degree orientation.
They stand on a platform under gravity. A user launches spherical projectiles at
different positions and speeds, then watches the actual collisions and collapse.
Keep the tower stable while untouched, transfer linear and angular motion through
contacts, respect the floor and other objects, and allow blocks to settle.
The screenshot fixes the visual presentation, not an exact collapse trajectory.
The shared shell already implements aiming, launch power, slow motion and rebuild.

## Kernel API

Export `createSimulation(config)` synchronously from kernel.mjs. `config` contains:

- `gravity: [0,-9.81,0]` in world units per second squared.
- `bodies`: 30 body descriptors, fully specified below and in makeConfig() in
  scene.mjs. You may clone or adopt them.
- `staticBoxes`: two stationary axis-aligned boxes described by `position`,
  `halfExtents`, `friction` and `restitution`. They have infinite mass.

Return an object with:

- `bodies`: an array of dynamic body objects with their original IDs, shapes,
  dimensions and masses. Each has `position: [x,y,z]` and a unit
  `quaternion: [x,y,z,w]` for its actual renderer-facing pose. Keep each body object
  identity stable for its lifetime. You can replace or mutate its pose arrays.
- `step(dt)`: advance the simulation by dt. The caller always uses dt = 1/120 s;
  internal substeps and iterations are allowed. Motion depends only on this clock
  and the inputs, not Date/performance/requestAnimationFrame/Math.random.
- `addBody(descriptor)`: append a newly launched sphere to `bodies` and RETURN its
  live body object. Initialise exactly the supplied position, velocity and mass.
- `removeBody(id)`: remove that dynamic body by ID. Used for old projectiles.
- optional `dispose()`: release resources; it must not affect other instances.

Each descriptor has `id`, `shape` (box or sphere), `mass`, `position`, `quaternion`,
`velocity: [vx,vy,vz]`, `angularVelocity: [wx,wy,wz]`, `friction`, `restitution`.
Boxes have `halfExtents: [hx,hy,hz]`; spheres have `radius`.
Initial velocity/angularVelocity are in world coordinates. Exposing your updated
velocity arrays is useful for self-tests but rendering uses positions/quaternions.

## Scene and interaction parameters

There are 30 blocks with half-extents [1.17,0.25,0.37], mass 1, friction 0.52 and
restitution 0.03. The visual bevel is cosmetic: use cuboid collision geometry.
For layer L = 0..9 and column C = 0..2, vertical position is 0.25 + 0.501*L.
Even layers: x=0, z=(C-1)*0.79, quaternion [0,0,0,1].
Odd layers: x=(C-1)*0.79, z=0, quaternion [0,sqrt(0.5),0,sqrt(0.5)].
All blocks start at rest. Their dimensions/orientations must not be replaced with
upright boxes or spheres after they rotate.

The platform has centre [0,-0.16,0] and half-extents [4.6,0.16,4], friction 0.7,
restitution 0.03. Its top is y=0. The surrounding floor has centre [0,-0.58,0],
half-extents [50,0.2,50], friction 0.8 and restitution 0.03; its top is y=-0.38.
Blocks may fall off the platform onto that lower floor; they must not float over
the platform edge or fall through either surface.

Projectiles have radius 0.36, mass 9, friction 0.65 and restitution 0.22. The
launcher begins at [0,1.05,6.2]. The supplied shell calculates each initial
velocity to reach the chosen target under gravity; the kernel must then simulate
its flight and collisions. Power ranges from 0.08 to 1; the corresponding
nominal flight time is 0.74 - 0.43*power seconds. Target points can be on any
visible block, including displaced blocks, or within x=-4..4, y=0.1..6, z=0.
Shots are separated by at least 0.75 simulation seconds. Multiple spheres can
coexist and must collide normally. Users can orbit and zoom but cannot grab blocks.

## Required physical behaviour

1. Stable untouched stack: support its own weight, without a timed freeze, fixed
   block positions, unexplained creeping, energy growth or spontaneous collapse.
2. Real impact: sphere/block and block/block contacts transfer momentum; off-centre
   contacts can cause rotation. Hitting the top, middle or side has different
   geometry-driven effects. A near miss must not trigger a collapse.
3. Contact geometry: oriented boxes, spheres and both static surfaces collide;
   avoid obvious interpenetration and fast projectiles tunnelling through blocks.
4. Settling: gravity, friction and modest restitution lead to a plausible resting
   pile, without endless jitter, hovering blocks or forces unrelated to contacts.
5. Robust interaction: repeated shots, removal and fresh instances work; return
   finite state throughout. Rebuild creates the same initial state. Slow motion
   is implemented by the caller; the same fixed steps produce the same motion.

You may choose any genuine numerical method and reasonable contact/friction
combination rules. Approximations are permitted; this is an interactive toy, not
an engineering simulator. They must preserve the visible outcomes above. No
particular energy error, toppled-block count or reference trajectory is required.
The on-screen knocked-down count is game feedback, not a benchmark grade.

## Measurement and delivery

All authored runtime logic must be in kernel.mjs. Only that file is counted and
submitted; supplied scene data, renderer, UI, dependencies and smoke code are not.
LoC is pinned canonical JavaScript formatting, excluding comments/blank lines,
with one line charged per 100 UTF-8 bytes (rounded up) for each canonical line.
Minifying, packing strings, embedding code or moving solver work elsewhere is not
an acceptable compactness technique. There is no fixed line limit.

No quality grade will be assigned. Outputs are preserved even if they do not
work; reported code size alone is not a claim of physics quality. The public
smoke check verifies the interface only, not any of the physical outcomes.

// Rigid bodies driven by sequential contact impulses. A sphere is a zero-sized box with a radius,
// a static box has infinite mass. Contacts are derived afresh from current poses every substep.
const MARGIN = 0.008;
const ZERO = [0, 0, 0];
const BASIS = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const CORNERS = [0, 1, 2, 3, 4, 5, 6, 7];
const SIGNS = CORNERS.map((n) => [1, 2, 4].map((bit) => (n & bit ? 1 : -1)));
// Corner index pairs. The first four edges run along local x and together touch every corner once.
const EDGES = [1, 2, 4].flatMap((bit) => CORNERS.filter((n) => n & bit).map((n) => [n, n - bit]));

const add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const minor = (a, b, i, j) => a[i] * b[j] - a[j] * b[i];
const cross = (a, b) => [minor(a, b, 1, 2), minor(a, b, 2, 0), minor(a, b, 0, 1)];
const unit = (v, length = Math.hypot(...v)) => v.map((x) => x / length);
const clamp = (v, limit) => Math.max(-limit, Math.min(limit, v));
const toLocal = (axes, v) => [dot(axes[0], v), dot(axes[1], v), dot(axes[2], v)];
const toWorld = (axes, v, origin) => axes.reduce((sum, axis, i) => add(sum, axis, v[i]), origin);
const reach = (box, axis) => dot(toLocal(box.axes, axis).map(Math.abs), box.halfExtents);

function createBody(descriptor) {
  const still = { mass: Infinity, velocity: ZERO, angularVelocity: ZERO, quaternion: [0, 0, 0, 1] };
  const body = { ...still, radius: 0, halfExtents: ZERO, ...descriptor };
  const { mass, radius, halfExtents: h } = body;
  body.inertia = h.map((v) => mass * ((dot(h, h) - v * v) / 3 + 0.4 * radius * radius));
  return body;
}

// Cache the world-space axes and corners belonging to a body's current pose.
function updatePose(body) {
  const { quaternion: q, halfExtents: h, position } = body;
  const bend = (v) => cross(q, add(cross(q, v), v, q[3]));
  body.axes = BASIS.map((axis) => add(axis, bend(axis), 2));
  body.corners = SIGNS.map((signs) => toWorld(body.axes, signs.map((s, i) => s * h[i]), position));
}

// One body's share of a constraint along axis: velocity per unit impulse and inverse mass.
function createSide(body, axis, point) {
  const turn = cross(add(point, body.position, -1), axis);
  const local = toLocal(body.axes, turn).map((v, i) => v / body.inertia[i]);
  const spin = toWorld(body.axes, local, ZERO);
  return { body, axis, turn, spin, give: 1 / body.mass + dot(turn, spin) };
}

const speed = ({ body, axis, turn }) => dot(axis, body.velocity) + dot(turn, body.angularVelocity);

function push({ body, axis, spin }, impulse) {
  body.velocity = add(body.velocity, axis, impulse / body.mass);
  body.angularVelocity = add(body.angularVelocity, spin, impulse);
}

// The range of t in [0, 1] for which start + t * along lies in a box inflated by margin.
function clip({ axes, position, halfExtents }, start, along, margin) {
  const offset = add(position, start, -1);
  let [enter, exit] = [0, 1];
  for (let i = 0; i < 3; i++) {
    const rate = dot(axes[i], along) || 1e-9;
    const middle = dot(axes[i], offset) / rate;
    const half = (halfExtents[i] + margin) / Math.abs(rate);
    enter = Math.max(enter, middle - half);
    exit = Math.min(exit, middle + half);
  }
  return [enter, exit];
}

// Sphere x against box or sphere y, using the closest point of y's box.
function touchSphere(x, y, contacts) {
  const local = toLocal(y.axes, add(x.position, y.position, -1));
  const nearest = toWorld(y.axes, local.map((v, i) => clamp(v, y.halfExtents[i])), y.position);
  const offset = add(x.position, nearest, -1);
  const distance = Math.hypot(...offset);
  const normal = unit(offset);
  const point = add(nearest, normal, y.radius);
  const gap = distance - x.radius - y.radius;
  if (distance && gap < MARGIN) contacts.push({ x, y, normal, point, gap, key: `${x.id} ${y.id}` });
}

function touch(x, y, contacts) {
  if (x.radius) return touchSphere(x, y, contacts);
  // Separating axis test: the axis of least overlap gives the contact normal, from y towards x.
  // Parallel edges have no cross product; their NaN depth fails both comparisons.
  const offset = add(x.position, y.position, -1);
  const faces = [...x.axes, ...y.axes];
  let best = { depth: Infinity };
  for (let i = 0; i < 15; i++) {
    const axis = i < 6 ? faces[i] : unit(cross(faces[i % 3], faces[Math.floor(i / 3) + 1]));
    const side = dot(axis, offset);
    const depth = reach(x, axis) + reach(y, axis) - Math.abs(side);
    if (depth < -MARGIN) return;
    if (depth < best.depth - 0.001) best = { depth, i, normal: unit(axis, Math.sign(side)) };
  }
  const { i, normal } = best;
  // Face contacts: corners inside the other box, and the far box's edges crossing the face rim.
  // Edge contacts: the middle of the stretch of x's edge that lies inside y.
  for (const [a, b, out] of [[x, y, normal], [y, x, unit(normal, -1)]])
    EDGES.forEach(([from, to], edge) => {
      const start = a.corners[from];
      const along = add(a.corners[to], start, -1);
      const [enter, exit] = clip(b, start, along, MARGIN);
      if (enter > exit) return;
      for (const t of i > 5 ? [(enter + exit) / 2] : [enter, exit]) {
        if (t % 1 ? a === (i < 3 ? x : y) : edge > 3) continue;
        const point = add(start, along, t);
        const gap = 2 * MARGIN - clip(b, point, out, 2 * MARGIN)[1];
        contacts.push({ x, y, normal, point, gap, key: `${a.id} ${b.id} ${edge} ${t === enter}` });
      }
    });
}

export function createSimulation({ gravity, bodies: blocks, staticBoxes }) {
  const bodies = blocks.map(createBody);
  const statics = staticBoxes.map((box, id) => createBody({ ...box, id }));
  let cache = new Map();

  function substep(dt) {
    const contacts = [];
    const rows = [];
    for (const body of bodies) body.velocity = add(body.velocity, gravity, dt);
    [...statics, ...bodies].forEach(updatePose);
    bodies.forEach((x, n) => {
      for (const y of [...statics, ...bodies.slice(0, n)]) touch(x, y, contacts);
    });
    // Every contact gets a normal and two friction rows, started from the previous impulses. The
    // cap keeps resting loads but not impacts, which would otherwise be replayed as energy.
    for (const { x, y, normal, point, gap, key } of contacts) {
      const forces = (cache.get(key) ?? ZERO).map((force) => clamp(force, 1));
      const friction = Math.sqrt(x.friction * y.friction);
      const restitution = (x.restitution + y.restitution) / 2;
      const tangent = unit(cross(normal, [1, 1, 1]));
      [normal, tangent, cross(normal, tangent)].forEach((axis, i) => {
        const a = createSide(x, axis, point);
        const b = createSide(y, unit(axis, -1), point);
        const bounce = restitution * Math.max(0, -speed(a) - speed(b) - 1);
        const target = i ? 0 : bounce - 5 * gap;
        rows.push({ key, a, b, i, forces, friction, target, mass: 1 / (a.give + b.give) });
      });
    }
    cache = new Map(rows.map(({ key, forces }) => [key, forces]));
    rows.forEach(({ a, b, i, forces }) => [a, b].forEach((side) => push(side, forces[i])));
    for (let n = 0; n < 12; n++)
      for (const { a, b, i, forces, friction, target, mass } of rows) {
        const wanted = forces[i] + mass * (target - speed(a) - speed(b));
        const force = i ? clamp(wanted, friction * forces[0]) : Math.max(0, wanted);
        push(a, force - forces[i]);
        push(b, force - forces[i]);
        forces[i] = force;
      }
    for (const body of bodies) {
      const { quaternion: q, angularVelocity: spin } = body;
      const turned = add(q, add(cross(spin, q), spin, q[3]), dt / 2);
      body.position = add(body.position, body.velocity, dt);
      body.quaternion = unit([...turned, q[3] - (dt / 2) * dot(spin, q)]);
      body.angularVelocity = spin.map((v) => v * (1 - dt));
    }
  }

  return {
    bodies,
    step: (dt) => [dt / 2, dt / 2].forEach((half) => substep(half)),
    addBody: (descriptor) => bodies[bodies.push(createBody(descriptor)) - 1],
    removeBody: (id) => bodies.splice(0, Infinity, ...bodies.filter((body) => body.id !== id)),
  };
}

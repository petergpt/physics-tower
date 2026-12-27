const SUBSTEPS = 2;
const ITERATIONS = 10;
const RELAXATIONS = 2;
const MARGIN = 0.03;
const OVERLAP = 0.01;
const SLOP = 0.001;
const TOLERANCE = 1e-5;
const WORLD_AXES = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const mad = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const sub = (a, b) => mad(a, b, -1);
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const scale = (a, s) => a.map((x) => x * s);
const push = (a, b, s) => {
  for (let i = 0; i < 3; i++) a[i] += b[i] * s;
};

// Spheres are zero-sized boxes with a radius, so both shapes share one code path.
function makeBody(descriptor) {
  const body = {
    quaternion: [0, 0, 0, 1],
    velocity: [0, 0, 0],
    angularVelocity: [0, 0, 0],
    mass: Infinity,
    ...structuredClone(descriptor),
  };
  const half = (body.half = body.halfExtents ?? [0, 0, 0]);
  const round = (body.round = body.radius ?? 0);
  body.inverseInertia = half.map(
    (h) => 1 / (body.mass * (0.4 * round ** 2 + (dot(half, half) - h * h) / 3)),
  );
  return orient(body);
}

function orient(body) {
  const q = body.quaternion;
  body.axes = WORLD_AXES.map((e) =>
    mad(e, cross(q, mad(cross(q, e), e, q[3])), 2),
  );
  body.reach = WORLD_AXES.map((e) => extent(body, e));
  return body;
}

const near = (p, q) => Math.hypot(...sub(p.point, q.point)) < 0.04;

const extent = (body, n) =>
  body.axes.reduce((sum, axis, i) => sum + body.half[i] * Math.abs(dot(axis, n)), body.round);

function closest(body, point) {
  const offset = sub(point, body.position);
  return body.axes.reduce((p, axis, i) => {
    const h = body.half[i];
    return mad(p, axis, Math.max(-h, Math.min(h, dot(offset, axis))));
  }, body.position);
}

// Separating-axis test: the axis of least penetration (or greatest gap), pointing from a to b.
function separation(a, b) {
  const delta = sub(b.position, a.position);
  const axes = [...a.axes, ...b.axes];
  for (const u of a.axes) for (const v of b.axes) axes.push(cross(u, v));
  axes.push(sub(b.position, closest(a, b.position)), sub(a.position, closest(b, a.position)));
  let best = { gap: -Infinity };
  for (const [i, axis] of axes.entries()) {
    const length = Math.hypot(...axis);
    if (length < 1e-4) continue;
    const distance = dot(axis, delta) / length;
    const normal = scale(axis, (distance < 0 ? -1 : 1) / length);
    const gap = Math.abs(distance) - extent(a, normal) - extent(b, normal);
    if (gap > MARGIN) return;
    if (gap > best.gap + (i < 6 ? 1e-5 : 0.002)) best = { gap, normal, face: i < 6 };
  }
  return best;
}

// End points of every edge of one box after clipping it to the volume of another.
function clippedEdges(box, other) {
  const points = [];
  for (let edge = 0; edge < 12; edge++) {
    const [i, j, k] = [edge % 3, (edge + 1) % 3, (edge + 2) % 3];
    const side = mad(box.position, box.axes[j], edge % 2 ? box.half[j] : -box.half[j]);
    const middle = mad(side, box.axes[k], edge < 6 ? box.half[k] : -box.half[k]);
    const offset = sub(middle, other.position);
    let [start, end] = [-box.half[i], box.half[i]];
    other.axes.forEach((axis, m) => {
      const slope = dot(box.axes[i], axis) + 1e-12;
      const centre = -dot(offset, axis) / slope;
      const reach = Math.abs(other.half[m] / slope);
      start = Math.max(start, centre - reach);
      end = Math.min(end, centre + reach);
    });
    if (start <= end) points.push(mad(middle, box.axes[i], start), mad(middle, box.axes[i], end));
  }
  return points;
}

function exitDistance(box, point, direction) {
  const offset = sub(point, box.position);
  return box.axes.reduce((least, axis, i) => {
    const slope = dot(axis, direction);
    if (Math.abs(slope) < 0.2) return least;
    return Math.min(least, box.half[i] / Math.abs(slope) - dot(offset, axis) / slope);
  }, Infinity);
}

function collide(a, b) {
  const delta = sub(b.position, a.position);
  const overlaps = delta.every((d, i) => Math.abs(d) < a.reach[i] + b.reach[i] + MARGIN);
  const hit = overlaps && separation(a, b);
  if (!hit) return [];
  const { gap, normal, face } = hit;
  if (a.round) return [{ point: mad(a.position, normal, a.round), gap, normal }];
  if (b.round) return [{ point: mad(b.position, normal, -b.round), gap, normal }];
  // Nudge a into b so nearly touching features intersect, then measure each point's true gap.
  const shift = Math.max(0, gap) + OVERLAP;
  const moved = { ...a, position: mad(a.position, normal, shift) };
  const opposite = scale(normal, -1);
  const depth = (p) => exitDistance(moved, p, normal) + exitDistance(b, p, opposite);
  return [...clippedEdges(moved, b), ...clippedEdges(b, moved)]
    .map((point) => ({ point, normal, gap: face ? shift - depth(point) : gap }))
    .sort((p, q) => p.gap - q.gap)
    .reduce((kept, c) => (kept.some((k) => near(k, c)) ? kept : [...kept, c]), []);
}

function makeRow(a, b, point, direction, impulse) {
  const [armA, armB] = [a, b].map((body) => cross(sub(point, body.position), direction));
  const [spinA, spinB] = [[a, armA], [b, armB]].map(([body, arm]) =>
    body.axes.reduce(
      (sum, axis, i) => mad(sum, axis, dot(axis, arm) * body.inverseInertia[i]),
      [0, 0, 0],
    ),
  );
  const mass = 1 / (1 / a.mass + 1 / b.mass + dot(armA, spinA) + dot(armB, spinB));
  return { a, b, direction, armA, armB, spinA, spinB, mass, impulse };
}

const speed = ({ a, b, direction, armA, armB }) =>
  dot(direction, b.velocity) - dot(direction, a.velocity) +
  dot(armB, b.angularVelocity) - dot(armA, a.angularVelocity);

function applyImpulse({ a, b, direction, spinA, spinB }, impulse) {
  push(a.velocity, direction, -impulse / a.mass);
  push(b.velocity, direction, impulse / b.mass);
  push(a.angularVelocity, spinA, -impulse);
  push(b.angularVelocity, spinB, impulse);
}

function prepare(a, b, contact, previous, h) {
  const { point, normal, gap } = contact;
  const side = cross(normal, Math.abs(normal[0]) > 0.7 ? [0, 1, 0] : [1, 0, 0]);
  const tangent = scale(side, 1 / Math.hypot(...side));
  const old = previous?.find((c) => near(c, contact));
  contact.rows = [normal, tangent, cross(normal, tangent)].map((direction, i) =>
    makeRow(a, b, point, direction, old?.rows[i].impulse ?? 0),
  );
  contact.friction = Math.sqrt(a.friction * b.friction);
  const approach = speed(contact.rows[0]);
  const bounce = -approach * Math.max(a.restitution, b.restitution);
  contact.target = approach * h + gap < 0 && approach < -0.2 ? bounce : -Math.max(0, gap) / h;
  contact.recovery = Math.min(2, Math.max(0, -gap - SLOP) * 0.15 / h);
  return contact;
}

// Projected Gauss-Seidel with accumulated impulses and Coulomb friction limits.
function solve(contacts, iterations, recover) {
  for (let n = 0; n < iterations; n++) {
    let change = 0;
    for (const { rows, friction, target, recovery } of contacts) {
      for (const row of rows) {
        const normal = row === rows[0];
        const goal = normal ? target + (recover ? recovery : 0) : 0;
        const limit = normal ? Infinity : friction * rows[0].impulse;
        const wanted = row.impulse + (goal - speed(row)) * row.mass;
        const impulse = Math.max(normal ? 0 : -limit, Math.min(limit, wanted));
        change = Math.max(change, Math.abs(impulse - row.impulse));
        applyImpulse(row, impulse - row.impulse);
        row.impulse = impulse;
      }
    }
    if (change < TOLERANCE) return;
  }
}

function move(body, h) {
  push(body.position, body.velocity, h);
  const { quaternion: q, angularVelocity: w } = body;
  const turned = mad(mad(q, w, (h / 2) * q[3]), cross(w, q), h / 2);
  turned.push(q[3] - (h / 2) * dot(w, q));
  body.quaternion = scale(turned, 1 / Math.hypot(...turned));
  orient(body);
}

export function createSimulation({ gravity, bodies: descriptors, staticBoxes }) {
  const bodies = descriptors.map(makeBody);
  const statics = staticBoxes.map(makeBody);
  let manifolds = new Map();

  function substep(h) {
    const previous = manifolds;
    manifolds = new Map();
    bodies.forEach((a, i) => {
      for (const b of [...statics, ...bodies.slice(i + 1)]) {
        const key = `${a.id}|${b.id ?? statics.indexOf(b)}`;
        const contacts = collide(a, b).map((c) => prepare(a, b, c, previous.get(key), h));
        if (contacts.length) manifolds.set(key, contacts);
      }
    });
    const contacts = [...manifolds.values()].flat();
    for (const body of bodies) {
      push(body.velocity, gravity, h);
      push(body.angularVelocity, body.angularVelocity, -0.3 * h);
    }
    for (const { rows } of contacts) for (const row of rows) applyImpulse(row, row.impulse);
    solve(contacts, ITERATIONS, true);
    for (const body of bodies) move(body, h);
    solve(contacts, RELAXATIONS, false);
  }

  return {
    bodies,
    step(dt) {
      for (let i = 0; i < SUBSTEPS; i++) substep(dt / SUBSTEPS);
    },
    addBody(descriptor) {
      const body = makeBody(descriptor);
      bodies.push(body);
      return body;
    },
    removeBody(id) {
      const index = bodies.findIndex((body) => body.id === id);
      if (index >= 0) bodies.splice(index, 1);
    },
  };
}

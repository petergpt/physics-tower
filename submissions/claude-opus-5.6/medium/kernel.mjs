const SUBSTEPS = 2;
const ITERATIONS = 6;
const SLOP = 0.002;
const SIGNS = [-1, 1];

const clamp = (x, low, high) => Math.min(Math.max(x, low), high);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const accumulate = (v, d, s) => {
  v[0] += d[0] * s;
  v[1] += d[1] * s;
  v[2] += d[2] * s;
};
const combine = (axes, c) => axes.reduce((sum, axis, i) => add(sum, axis, c[i]), [0, 0, 0]);
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const scale = (v, s) => [v[0] * s, v[1] * s, v[2] * s];
const normalize = (v) => scale(v, 1 / Math.sqrt(dot(v, v)));
const reach = (body, n) =>
  body.halfExtents.reduce((sum, h, i) => sum + h * Math.abs(dot(body.axes[i], n)), 0);

function createBody(descriptor) {
  const body = {
    mass: Infinity,
    radius: 0,
    halfExtents: [0, 0, 0],
    quaternion: [0, 0, 0, 1],
    velocity: [0, 0, 0],
    angularVelocity: [0, 0, 0],
    ...structuredClone(descriptor),
  };
  const { mass, radius, halfExtents: h } = body;
  body.inverseInertia = h.map((x) => 3 / (mass * (dot(h, h) - x * x + 1.2 * radius ** 2)));
  integrate(body, 0);
  return body;
}

function integrate(body, h) {
  const { quaternion: q, angularVelocity: w } = body;
  body.position = add(body.position, body.velocity, h);
  body.velocity = scale(body.velocity, 1);
  body.angularVelocity = scale(w, 1);
  const turn = add(cross(w, q), w, q[3]);
  const next = [...add(q, turn, h / 2), q[3] - (dot(w, q) * h) / 2];
  const unit = next.map((x) => x / Math.hypot(...next));
  body.quaternion = unit;
  body.axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map((v) => {
    const t = cross(unit, v);
    return add(add(v, t, 2 * unit[3]), cross(unit, t), 2);
  });
}

// Closest point on a box; another sphere is a zero-size box with a radius.
function collideSphere(a, sphere) {
  const offset = add(sphere.position, a.position, -1);
  const local = a.halfExtents.map((h, i) => clamp(dot(offset, a.axes[i]), -h, h));
  const gap = add(offset, combine(a.axes, local), -1);
  const distance = Math.hypot(...gap);
  const normal = normalize(distance > 1e-6 ? gap : offset);
  const point = add(sphere.position, normal, -sphere.radius);
  return [{ key: 0, point, normal, depth: a.radius + sphere.radius - distance }];
}

// Clip each edge of one box against another, giving vertices of their intersection.
function clipEdges(a, b) {
  const points = [];
  for (const i of [0, 1, 2])
    for (const u of SIGNS)
      for (const v of SIGNS) {
        const corner = [0, 0, 0];
        corner[(i + 1) % 3] = u * a.halfExtents[(i + 1) % 3];
        corner[(i + 2) % 3] = v * a.halfExtents[(i + 2) % 3];
        const middle = add(a.position, combine(a.axes, corner));
        const offset = add(middle, b.position, -1);
        let [low, high] = [-a.halfExtents[i], a.halfExtents[i]];
        b.axes.forEach((axis, k) => {
          const slope = dot(a.axes[i], axis) || 1e-12;
          const center = -dot(offset, axis) / slope;
          const extent = b.halfExtents[k] / Math.abs(slope);
          low = Math.max(low, center - extent);
          high = Math.min(high, center + extent);
        });
        for (const t of low < high ? [low, high] : [])
          points.push({ key: [a.id, i, u, v, t === low], point: add(middle, a.axes[i], t) });
      }
  return points;
}

// The least-overlapping separating axis supplies the contact normal and reference face.
function collideBoxes(a, b) {
  const offset = add(b.position, a.position, -1);
  let best = { depth: Infinity };
  for (let i = 0; i < 15; i++) {
    const face = i < 3 ? a.axes[i] : b.axes[i - 3];
    const axis = face ?? cross(a.axes[i % 3], b.axes[Math.floor(i / 3) - 2]);
    if (dot(axis, axis) < 1e-4) continue;
    const n = normalize(axis);
    const distance = dot(offset, n);
    const depth = reach(a, n) + reach(b, n) - Math.abs(distance);
    if (depth <= 0) return [];
    if (depth < best.depth - 5e-4)
      best = { depth, normal: scale(n, distance < 0 ? -1 : 1), onB: face && i > 2 };
  }
  const { normal, onB } = best;
  const [face, side] = onB ? [b, -1] : [a, 1];
  const plane = side * dot(face.position, normal) + reach(face, normal);
  return [...clipEdges(a, b), ...clipEdges(b, a)].map((contact) => ({
    ...contact,
    normal,
    depth: plane - side * dot(contact.point, normal),
  }));
}

const relativeSpeed = ({ a, b, n, ra, rb }) =>
  dot(n, b.velocity) -
  dot(n, a.velocity) +
  dot(rb, b.angularVelocity) -
  dot(ra, a.angularVelocity);

function applyImpulse({ a, b, n, ta, tb }, impulse) {
  accumulate(a.velocity, n, -impulse / a.mass);
  accumulate(b.velocity, n, impulse / b.mass);
  accumulate(a.angularVelocity, ta, -impulse);
  accumulate(b.angularVelocity, tb, impulse);
}

// One constraint row: r* are angular Jacobians, t* their inertia-weighted responses.
function createRow(a, b, point, n, support) {
  const angular = (body) => {
    const r = cross(add(point, body.position, -1), n);
    const local = body.inverseInertia.map((inverse, i) => inverse * dot(body.axes[i], r));
    return [r, combine(body.axes, local)];
  };
  const [ra, ta] = angular(a);
  const [rb, tb] = angular(b);
  const mass = 1 / (1 / a.mass + 1 / b.mass + dot(ra, ta) + dot(rb, tb));
  const friction = Math.sqrt(a.friction * b.friction);
  return { a, b, n, ra, rb, ta, tb, mass, support, friction, impulse: 0, bounce: 0, push: 0 };
}

function createRows(a, b, { point, normal, depth }, h) {
  const row = createRow(a, b, point, normal);
  const speed = relativeSpeed(row);
  row.bounce = speed < -0.5 ? -speed * Math.max(a.restitution, b.restitution) : 0;
  row.push = clamp((0.2 * (depth - SLOP)) / h, 0, 3);
  const tangent = normalize(cross(normal, Math.abs(normal[0]) < 0.6 ? [1, 0, 0] : [0, 1, 0]));
  const slides = [tangent, cross(normal, tangent)];
  return [row, ...slides.map((t) => createRow(a, b, point, t, row))];
}

function solve(rows, iterations, pushing) {
  for (let i = 0; i < iterations; i++)
    for (const row of rows) {
      const { support, bounce, push } = row;
      const target = pushing ? Math.max(bounce, push) : bounce;
      const limit = support ? row.friction * support.impulse : Infinity;
      const wanted = row.impulse + (target - relativeSpeed(row)) * row.mass;
      const next = clamp(wanted, support ? -limit : 0, limit);
      applyImpulse(row, next - row.impulse);
      row.impulse = next;
    }
}

export function createSimulation({ gravity, bodies: descriptors, staticBoxes }) {
  const bodies = descriptors.map(createBody);
  const statics = staticBoxes.map((box, id) => createBody({ id, ...box }));
  let cache = new Map();

  function substep(h) {
    const rows = [];
    const previous = cache;
    cache = new Map();
    bodies.forEach((b, i) => {
      for (const a of [...statics, ...bodies.slice(0, i)])
        for (const contact of b.radius ? collideSphere(a, b) : collideBoxes(a, b)) {
          if (contact.depth < 1e-6) continue;
          const key = `${a.id}|${b.id}|${contact.key}`;
          const group = createRows(a, b, contact, h);
          group.forEach((row, k) => (row.impulse = previous.get(key)?.[k].impulse ?? 0));
          cache.set(key, group);
          rows.push(...group);
        }
    });
    for (const body of bodies) accumulate(body.velocity, gravity, h);
    for (const row of rows) applyImpulse(row, row.impulse);
    solve(rows, ITERATIONS, true);
    for (const body of bodies) integrate(body, h);
    solve(rows, 2, false);
  }

  return {
    bodies,
    step(dt) {
      for (let i = 0; i < SUBSTEPS; i++) substep(dt / SUBSTEPS);
    },
    addBody(descriptor) {
      const body = createBody(descriptor);
      bodies.push(body);
      return body;
    },
    removeBody(id) {
      const index = bodies.findIndex((body) => body.id === id);
      if (index >= 0) bodies.splice(index, 1);
    },
  };
}

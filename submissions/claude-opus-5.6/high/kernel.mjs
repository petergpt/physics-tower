const MARGIN = 0.005;
const ZERO = [0, 0, 0];
const BASIS = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = ([a, b, c], [x, y, z]) => [b * z - c * y, c * x - a * z, a * y - b * x];
const add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const distance = (a, b) => Math.hypot(...add(a, b, -1));
const unit = (v, size = Math.hypot(...v)) => v.map((x) => x / size);
const clamp = (x, low, high) => Math.max(low, Math.min(high, x));
const toLocal = (body, v) => body.axes.map((axis) => dot(axis, v));
const toWorld = (body, v) => body.axes.reduce((sum, axis, i) => add(sum, axis, v[i]), ZERO);
const reach = (body, v) => dot(body.half, toLocal(body, v).map(Math.abs));

// Refresh world axes and bounds after a pose change.
function orient(body) {
  const q = body.quaternion;
  body.axes = BASIS.map((e) => {
    const t = cross(q, e);
    return add(add(e, t, 2 * q[3]), cross(q, t), 2);
  });
  body.bound = BASIS.map((e) => MARGIN + body.ball + reach(body, e));
  return body;
}

// A sphere is a box of zero extent with a rounding radius; Infinity mass is immovable.
function prepare(body) {
  body.half = body.halfExtents ?? ZERO;
  body.ball = body.radius ?? 0;
  const size = dot(body.half, body.half);
  body.spin = body.half.map((h) => 1 / body.mass / ((size - h * h) / 3 + 0.4 * body.ball ** 2));
  return orient(body);
}

// Closest point on box (or sphere centre) b to sphere a.
function sphereContact(a, b, emit) {
  const local = toLocal(b, add(a.position, b.position, -1));
  const gap = local.map((x, i) => x - clamp(x, -b.half[i], b.half[i]));
  const length = Math.hypot(...gap);
  const depth = a.ball + b.ball - length;
  const normal = unit(toWorld(b, gap));
  if (length > 0 && depth > -MARGIN) emit(add(a.position, normal, -a.ball), normal, depth);
}

// Least-overlap axis gives the normal; edges of each box clipped by the other give the points.
function boxContacts(a, b, emit) {
  const offset = add(a.position, b.position, -1);
  const edges = a.axes.flatMap((u) => b.axes.map((v) => cross(u, v)));
  let least = Infinity;
  let normal;
  let crossing;
  const points = [];
  [...a.axes, ...b.axes, ...edges].forEach((axis, i) => {
    if (Math.hypot(...axis) < 0.01) return;
    const n = unit(axis);
    const overlap = reach(a, n) + reach(b, n) - Math.abs(dot(offset, n)) + (i > 5 ? 0.005 : 0);
    if (overlap >= least) return;
    least = overlap;
    crossing = i > 5;
    normal = add(ZERO, n, dot(offset, n) < 0 ? -1 : 1);
  });
  [[a, b, 1], [b, a, -1]].forEach(([edged, solid, sign]) => {
    const out = toLocal(solid, normal).map((x) => x * sign);
    for (let edge = 0; edge < 12; edge++) {
      const k = edge >> 2;
      const side = (i) => (i === k ? 0 : edge & ((i - k + 3) % 3) ? 1 : -1);
      const corner = edged.half.map((h, i) => h * side(i));
      const start = add(edged.position, toWorld(edged, corner));
      const origin = toLocal(solid, add(start, solid.position, -1));
      const along = toLocal(solid, edged.axes[k]).map((x) => x || 1e-12);
      const ends = along.map((x, i) => (solid.half[i] + MARGIN) / Math.abs(x));
      const low = Math.max(-edged.half[k], ...along.map((x, i) => -origin[i] / x - ends[i]));
      const high = Math.min(edged.half[k], ...along.map((x, i) => -origin[i] / x + ends[i]));
      if (low >= high) continue;
      for (const t of crossing ? [(low + high) / 2] : [low, high]) {
        const exits = out.map((x, i) => {
          const room = solid.half[i] - Math.sign(x) * (origin[i] + along[i] * t);
          return Math.abs(x) > 0.5 ? room / Math.abs(x) : Infinity;
        });
        points.push({ point: add(start, edged.axes[k], t), depth: Math.min(...exits) });
      }
    }
  });
  points.sort((p, q) => q.depth - p.depth);
  points.forEach(({ point, depth }, i) => {
    if (points.slice(0, i).some((p) => distance(p.point, point) < 0.03)) return;
    emit(point, normal, depth);
  });
}

function push(row, impulse) {
  for (const { body, linear, turn } of row.sides) {
    for (let i = 0; i < 3; i++) {
      body.velocity[i] += (linear[i] * impulse) / body.mass;
      body.angularVelocity[i] += turn[i] * impulse;
    }
  }
}

const speedAt = (s) => dot(s.linear, s.body.velocity) + dot(s.angular, s.body.angularVelocity);
const speedOf = ([a, b]) => speedAt(a) + speedAt(b);

function solve(contacts) {
  for (const { rows, friction } of contacts) {
    for (const row of rows) {
      const limit = row === rows[0] ? Infinity : friction * rows[0].impulse;
      const wanted = row.impulse + (row.target - speedOf(row.sides)) * row.mass;
      const impulse = clamp(wanted, row === rows[0] ? 0 : -limit, limit);
      push(row, impulse - row.impulse);
      row.impulse = impulse;
    }
  }
}

function makeContact(a, b, point, normal, depth, dt, old) {
  const tangent = unit(cross(normal, Math.abs(normal[0]) > 0.6 ? [0, 1, 0] : [1, 0, 0]));
  const bias = (Math.min(depth, 0) + clamp(0.2 * (depth - 0.004), 0, 2 * dt)) / dt;
  const rows = [normal, tangent, cross(normal, tangent)].map((direction, k) => {
    const sides = [a, b].map((body, side) => {
      const linear = add(ZERO, direction, side ? -1 : 1);
      const angular = cross(add(point, body.position, -1), linear);
      const turn = toWorld(body, toLocal(body, angular).map((x, i) => x * body.spin[i]));
      return { body, linear, angular, turn };
    });
    const speed = speedOf(sides);
    const bounce = speed < -0.5 ? -speed * Math.max(a.restitution, b.restitution) : -Infinity;
    return {
      sides,
      impulse: clamp(old?.rows[k].impulse ?? 0, -0.5, 0.5),
      mass: 1 / sides.reduce((sum, s) => sum + 1 / s.body.mass + dot(s.angular, s.turn), 0),
      target: k ? 0 : Math.max(bounce, bias),
    };
  });
  return { a, b, point, rows, friction: Math.sqrt(a.friction * b.friction) };
}

export function createSimulation(config) {
  const { gravity, bodies, staticBoxes } = structuredClone(config);
  const still = { mass: Infinity, quaternion: [0, 0, 0, 1], velocity: ZERO, angularVelocity: ZERO };
  const statics = staticBoxes.map((box) => prepare({ ...box, ...still }));
  let contacts = [];
  bodies.forEach(prepare);

  function move(body, dt) {
    const [x, y, z, w] = body.quaternion;
    const spin = body.angularVelocity;
    const turn = add(spin.map((s) => s * w), cross(spin, [x, y, z]));
    body.position = add(body.position, body.velocity, dt);
    body.quaternion = unit([...add([x, y, z], turn, dt / 2), w - (dot(spin, [x, y, z]) * dt) / 2]);
    body.angularVelocity = spin.map((s) => s * (1 - 0.3 * dt));
    orient(body);
  }

  return {
    bodies,
    step(dt) {
      for (const body of bodies) body.velocity = add(body.velocity, gravity, dt);
      const previous = contacts;
      contacts = [];
      const all = [...statics, ...bodies];
      all.forEach((q, i) => {
        for (const p of all.slice(Math.max(i + 1, statics.length))) {
          const gaps = add(p.position, q.position, -1).map(Math.abs);
          if (gaps.some((x, k) => x > p.bound[k] + q.bound[k])) continue;
          const [a, b] = p.ball || !q.ball ? [p, q] : [q, p];
          (a.ball ? sphereContact : boxContacts)(a, b, (point, normal, depth) => {
            const same = (c) => c.a === a && c.b === b && distance(c.point, point) < 0.03;
            contacts.push(makeContact(a, b, point, normal, depth, dt, previous.find(same)));
          });
        }
      });
      for (const { rows } of contacts) for (const row of rows) push(row, row.impulse);
      for (let i = 0; i < 8; i++) solve(contacts);
      for (const body of bodies) move(body, dt);
    },
    addBody(descriptor) {
      const body = prepare(structuredClone(descriptor));
      bodies.push(body);
      return body;
    },
    removeBody(id) {
      const index = bodies.findIndex((body) => body.id === id);
      if (index >= 0) bodies.splice(index, 1);
    },
  };
}

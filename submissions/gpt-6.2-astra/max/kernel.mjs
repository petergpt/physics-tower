const basis = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const zero = [0, 0, 0];
const skin = 0.003;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const plus = (a, b, s = 1) => [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]];
const minus = (a, b) => plus(a, b, -1);
const scale = (v, s) => plus(zero, v, s);
const length = v => Math.sqrt(dot(v, v));
const local = (axes, v) => axes.map(axis => dot(axis, v));
const world = (axes, v) => zero.map((_, i) =>
  axes[0][i] * v[0] + axes[1][i] * v[1] + axes[2][i] * v[2]);

function extent(b, n) {
  return Math.abs(dot(b.span[0], n)) + Math.abs(dot(b.span[1], n)) + Math.abs(dot(b.span[2], n));
}
function frame(b, momentum) {
  const q = b.quaternion;
  b.axes = b.radius ? basis : basis.map(e => plus(e, cross(q, plus(cross(q, e), e, q[3])), 2));
  b.span = b.halfExtents?.map((h, i) => scale(b.axes[i], h));
  b.bounds = basis.map(e => b.radius || extent(b, e));
  b.tensor = basis.map(e => world(b.axes, b.inertia.map((s, i) => s * dot(b.axes[i], e))));
  if (momentum) b.angularVelocity = local(b.tensor, momentum);
  b.tipSpeed = b.span ? length(b.angularVelocity) * length(b.halfExtents) : 0;
  return b;
}
function body(d, key) {
  const h = d.halfExtents, inv = d.mass ? 1 / d.mass : 0;
  const inertia = basis.map((_, i) => d.radius ? 2.5 * inv / d.radius ** 2 :
    3 * inv / (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2));
  return frame({
    ...d, key, inv, inertia, size: d.radius || Math.min(...h),
    position: [...d.position], quaternion: [...(d.quaternion ?? [0, 0, 0, 1])],
    velocity: [...(d.velocity ?? zero)], angularVelocity: [...(d.angularVelocity ?? zero)],
  });
}

function face(b, direction) {
  const d = local(b.axes, direction), alignment = d.map(Math.abs);
  const k = alignment.indexOf(Math.max(...alignment));
  return {
    center: plus(b.position, b.span[k], Math.sign(d[k])), normal: b.axes[k],
    u: b.span[(k + 1) % 3], v: b.span[(k + 2) % 3],
  };
}
function clip(poly, normal, limit) {
  const out = [];
  let a = poly.at(-1);
  for (const b of poly) {
    const da = limit - dot(a, normal), db = limit - dot(b, normal);
    if ((da < 0) !== (db < 0)) out.push(plus(a, minus(b, a), da / (da - db)));
    if (db >= 0) out.push(b);
    a = b;
  }
  return out;
}
function boxes(a, b, margin, hit) {
  const delta = minus(b.position, a.position);
  const edges = a.axes.flatMap(u => b.axes.map(v => cross(u, v)));
  let best = Infinity, n;
  for (const axis of [...a.axes, ...b.axes, ...edges]) {
    const len = length(axis);
    if (len < 1e-6) continue;
    const side = dot(delta, axis);
    const depth = (extent(a, axis) + extent(b, axis) - Math.abs(side)) / len;
    if (depth < -margin) return;
    if (depth < best - 1e-6) {
      best = depth;
      n = scale(axis, (side < 0 ? -1 : 1) / len);
    }
  }
  // Project the two support faces along the separating axis. Clipping their
  // footprints retains the crossing point even when two skew edges meet.
  const f = face(a, n), g = face(b, scale(n, -1)), offset = minus(f.center, g.center);
  const depthAxis = scale(g.normal, 1 / dot(n, g.normal));
  let poly = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([x, y]) => plus(plus(offset, f.u, x), f.v, y));
  for (const edge of [g.u, g.v]) {
    const side = plus(edge, depthAxis, -dot(n, edge));
    for (const sign of [-1, 1]) poly = clip(poly, scale(side, sign), dot(edge, edge));
  }
  for (const p of poly) {
    const depth = dot(p, depthAxis);
    if (depth >= -margin) hit(plus(plus(g.center, p), n, -depth / 2), n, depth);
  }
}
function sphere(a, b, margin, hit) {
  let offset = minus(b.position, a.position), inset = a.radius || 0, fallback = basis[0];
  if (a.span) {
    const x = local(a.axes, offset);
    const gaps = x.map((v, i) => Math.abs(v) - a.halfExtents[i]);
    const nearest = Math.max(...gaps), k = gaps.indexOf(nearest);
    fallback = scale(a.axes[k], Math.sign(x[k]) || 1);
    inset = Math.max(0, -nearest);
    offset = world(a.axes, gaps.map((g, i) => Math.max(0, g) * Math.sign(x[i])));
  }
  const distance = length(offset), depth = b.radius + inset - distance;
  if (depth < -margin) return;
  const n = distance > 1e-10 ? scale(offset, 1 / distance) : fallback;
  hit(plus(b.position, n, depth / 2 - b.radius), n, depth);
}

const angularMap = (b, r) => b.tensor.map(row => cross(row, r));
const speedAt = (b, r) => plus(b.velocity, cross(b.angularVelocity, r));
function contact(a, b, p, n, depth, dt, old) {
  const ra = minus(p, a.position), rb = minus(p, b.position), inv = a.inv + b.inv;
  const ma = angularMap(a, ra), mb = angularMap(b, rb);
  const relative = () => minus(speedAt(b, rb), speedAt(a, ra));
  const apply = j => {
    for (let i = 0; i < 3; i++) {
      a.velocity[i] -= a.inv * j[i];
      b.velocity[i] += b.inv * j[i];
      a.angularVelocity[i] -= dot(ma[i], j);
      b.angularVelocity[i] += dot(mb[i], j);
    }
  };
  // Point velocity change for one unit of normal impulse, including rotation.
  const response = plus(plus(scale(n, inv), cross(local(ma, n), ra)), cross(local(mb, n), rb));
  const incoming = dot(relative(), n), mu = Math.sqrt(a.friction * b.friction);
  const recovery = 1 / (0.044 + dt), bias = Math.min(recovery * depth, (depth + skin) / dt);
  const gap = Math.min(0, bias), bounce = incoming < -1 ? Math.max(a.restitution, b.restitution) : 0;
  const goal = Math.max(bias, gap + bounce * (gap - incoming));
  const softness = incoming < -1 ? 0 : recovery * inv / (18000 * dt);
  const normalMass = 1 / (dot(n, response) + softness), tangentMass = 0.2 / inv;
  return {
    dt, apply, impulse: old ? scale(old.impulse, dt / old.dt) : zero,
    solve() {
      const v = relative(), before = dot(this.impulse, n);
      const load = Math.max(0, before + (goal - dot(v, n) - softness * before) * normalMass);
      const trial = plus(this.impulse, plus(v, response, load - before), -tangentMass);
      const tangent = plus(trial, n, -dot(trial, n));
      const j = plus(scale(n, load), tangent, Math.min(1, mu * load / (length(tangent) || 1)));
      const change = minus(j, this.impulse);
      apply(change);
      this.impulse = j;
      return dot(change, change);
    },
  };
}
function advance(b, dt) {
  b.position = plus(b.position, b.velocity, dt);
  const q = b.quaternion, w = b.angularVelocity;
  const momentum = world(b.axes, b.inertia.map((s, i) => dot(b.axes[i], w) / s));
  const mid = plus(w, local(b.tensor, cross(momentum, w)), dt / 2);
  const next = [...plus(q, plus(cross(mid, q), mid, q[3]), dt / 2), q[3] - dt * dot(mid, q) / 2];
  const norm = Math.hypot(...next);
  b.quaternion = next.map(x => x / norm);
  frame(b, momentum);
}

export function createSimulation(config) {
  let serial = 0, cache = new Map();
  const make = d => body(d, serial++);
  const fixed = config.staticBoxes.map(make), bodies = config.bodies.map(make);
  function step(dt, splits = 3) {
    const prior = [...fixed], pairs = [];
    for (const moving of bodies) {
      for (const other of prior) {
        const speed = length(minus(other.velocity, moving.velocity)) + other.tipSpeed + moving.tipSpeed;
        const travel = dt * speed;
        if (moving.bounds.some((h, i) => Math.abs(moving.position[i] - other.position[i]) >
          h + other.bounds[i] + travel + skin)) continue;
        if (splits && travel > Math.min(other.size, moving.size)) {
          step(dt / 2, splits - 1);
          step(dt / 2, splits - 1);
          return;
        }
        pairs.push(other.radius && !moving.radius ? [moving, other] : [other, moving]);
      }
      prior.push(moving);
    }
    for (const b of bodies) b.velocity = plus(b.velocity, config.gravity, dt);
    const previous = cache;
    cache = new Map();
    for (const [a, b] of pairs) {
      (b.radius ? sphere : boxes)(a, b, a.inv ? skin : 0.09, (p, n, depth) => {
        // Merge nearly coincident vertices and reuse the previous contact impulse.
        const key = [a.key, b.key, ...p.map(x => Math.round(x * 64))].join();
        cache.set(key, contact(a, b, p, n, depth, dt, previous.get(key)));
      });
    }
    const constraints = [...cache.values()];
    for (const c of constraints) c.apply(c.impulse);
    for (let pass = 0; pass < 3 * (1 + splits); pass++) {
      let change = 0;
      for (const c of constraints) change += c.solve();
      if (change < 1e-16) break;
    }
    for (const b of bodies) advance(b, dt);
  }
  return {
    bodies, step,
    addBody(d) {
      const b = make(d);
      bodies.push(b);
      return b;
    },
    removeBody(id) {
      const i = bodies.findIndex(b => b.id === id);
      if (i >= 0) bodies.splice(i, 1);
    },
  };
}

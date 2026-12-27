const add = (a, b) => a.map((x, i) => x + b[i]);
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => a.map(x => x * s);
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = ([x, y, z], [a, b, c]) => [y * c - z * b, z * a - x * c, x * b - y * a];
const length = a => Math.sqrt(dot(a, a));
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const basis = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const skin = 0.004;

function prepare(d, index, dynamic) {
  const {mass, radius, halfExtents: h, quaternion = [0, 0, 0, 1]} = d;
  const inv = dynamic ? 1 / mass : 0;
  return {
    ...d, index, inv, quaternion: quaternion.slice(), position: d.position.slice(),
    velocity: d.velocity?.slice() ?? [0, 0, 0],
    angularVelocity: d.angularVelocity?.slice() ?? [0, 0, 0],
    push: [0, 0, 0], turn: [0, 0, 0],
    inertia: basis.map((_, i) => h
      ? 3 * inv / (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2)
      : 2.5 * inv / radius ** 2),
  };
}

function geometry(b) {
  const q = b.quaternion.slice(0, 3);
  b.axes = basis.map(v => {
    const t = mul(cross(q, v), 2);
    return add(v, add(mul(t, b.quaternion[3]), cross(q, t)));
  });
  b.bounds = basis.map(n => extent(b, n));
}

function extent(b, n) {
  return b.radius ?? b.axes.reduce((sum, u, i) => sum + Math.abs(dot(u, n)) * b.halfExtents[i], 0);
}

function clip(points, center, normal, limit) {
  const result = [];
  for (let i = 0; i < points.length; i++) {
    const a = points[i], b = points[(i + 1) % points.length];
    const da = dot(sub(a, center), normal) - limit;
    const db = dot(sub(b, center), normal) - limit;
    if (da <= 0) result.push(a);
    if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
      result.push(add(a, mul(sub(b, a), da / (da - db))));
    }
  }
  return result;
}

function support(b, n, skip = -1) {
  return b.axes.reduce((p, u, i) => i === skip ? p
    : add(p, mul(u, (dot(u, n) >= 0 ? 1 : -1) * b.halfExtents[i])), b.position);
}

function face(a, b, n, axis) {
  const center = add(a.position, mul(n, a.halfExtents[axis]));
  const alignment = b.axes.map(u => dot(u, n));
  const absolute = alignment.map(Math.abs);
  const k = absolute.indexOf(Math.max(...absolute));
  const incident = add(b.position, mul(b.axes[k], -Math.sign(alignment[k]) * b.halfExtents[k]));
  const i = (k + 1) % 3, j = (k + 2) % 3;
  const u = mul(b.axes[i], b.halfExtents[i]), v = mul(b.axes[j], b.halfExtents[j]);
  let points = [add(u, v), sub(u, v), mul(add(u, v), -1), sub(v, u)];
  points = points.map(p => add(p, incident));
  for (let s = 0; s < 3; s++) {
    if (s === axis) continue;
    for (const sign of [-1, 1]) {
      points = clip(points, center, mul(a.axes[s], sign), a.halfExtents[s]);
    }
  }
  return points.map(p => {
    const gap = dot(sub(p, center), n);
    return {p: sub(p, mul(n, gap * 0.5)), gap};
  }).filter(c => c.gap <= skin);
}

function boxes(a, b, delta) {
  let n, best = -Infinity, gap, i, j;
  function axis(u, x, y, edge = false) {
    const d = dot(u, delta);
    const separation = Math.abs(d) - extent(a, u) - extent(b, u);
    const score = separation - (edge ? 0.008 : 0);
    if (score > best) {
      [n, best, gap, i, j] = [mul(u, d >= 0 ? 1 : -1), score, separation, x, y];
    }
    return separation <= skin;
  }
  for (let k = 0; k < 3; k++) {
    if (!axis(a.axes[k], k, -1) || !axis(b.axes[k], -1, k)) return;
  }
  for (let x = 0; x < 3; x++) {
    for (let y = 0; y < 3; y++) {
      const u = cross(a.axes[x], b.axes[y]), size = length(u);
      if (size > 1e-5 && !axis(mul(u, 1 / size), x, y, true)) return;
    }
  }
  const reverse = mul(n, -1);
  let points;
  if (j < 0) points = face(a, b, n, i);
  else if (i < 0) points = face(b, a, reverse, j);
  else {
    const p = support(a, n, i), q = support(b, reverse, j);
    const u = a.axes[i], v = b.axes[j], d = sub(q, p), uv = dot(u, v);
    const h = a.halfExtents[i], k = b.halfExtents[j];
    let s = clamp((dot(d, u) - uv * dot(d, v)) / (1 - uv * uv), -h, h);
    const t = clamp(s * uv - dot(d, v), -k, k);
    s = clamp(dot(d, u) + t * uv, -h, h);
    points = [{p: mul(add(add(p, mul(u, s)), add(q, mul(v, t))), 0.5), gap}];
  }
  return {n, points};
}

// Sphere is B. In the interior case choose the nearest exit face.
function sphere(a, b, delta) {
  let offset = delta, inside = 0;
  if (a.halfExtents) {
    const local = a.axes.map(u => dot(u, delta));
    const clearances = local.map((x, i) => a.halfExtents[i] - Math.abs(x));
    inside = Math.min(...clearances);
    offset = a.axes.reduce((sum, u, i) =>
      add(sum, mul(u, -Math.sign(local[i]) * Math.min(0, clearances[i]))), [0, 0, 0]);
    if (inside >= 0) {
      const i = clearances.indexOf(inside);
      offset = mul(a.axes[i], local[i] >= 0 ? 1 : -1);
    }
  }
  const size = length(offset);
  const n = size ? mul(offset, 1 / size) : basis[0];
  const distance = a.halfExtents && inside >= 0 ? -inside : size;
  const gap = distance - b.radius - (a.radius ?? 0);
  if (gap > skin) return;
  const p = add(b.position, mul(n, -gap * 0.5 - b.radius));
  return {n, points: [{p, gap}]};
}

function moment(b, torque) {
  if (!b.inv) return [0, 0, 0];
  return b.axes.reduce((sum, u, i) =>
    add(sum, mul(u, dot(u, torque) * b.inertia[i])), [0, 0, 0]);
}

function response(c, u) {
  const ra = cross(c.ra, u), rb = cross(c.rb, u);
  const a = moment(c.a, ra), b = moment(c.b, rb);
  return {u, a, b, ra, rb, dv: add(mul(u, c.a.inv + c.b.inv),
    add(cross(a, c.ra), cross(b, c.rb)))};
}

function speed(c, {u, ra, rb}) {
  return dot(c.b.velocity, u) - dot(c.a.velocity, u)
    + dot(c.b.angularVelocity, rb) - dot(c.a.angularVelocity, ra);
}

function kick(v, w, s, u, spin, f) {
  for (let i = 0; i < 3; i++) {
    v[i] += s * u[i];
    w[i] += f * spin[i];
  }
}

function impulse(c, axis, f) {
  if (!f) return;
  const {a, b} = c;
  if (a.inv) kick(a.velocity, a.angularVelocity, -a.inv * f, axis.u, axis.a, -f);
  kick(b.velocity, b.angularVelocity, b.inv * f, axis.u, axis.b, f);
}

function constraint(a, b, n, {p, gap}, old, dt) {
  const c = {a, b, p, ra: sub(p, a.position), rb: sub(p, b.position)};
  const t = cross(n, Math.abs(n[0]) < 0.7 ? basis[0] : basis[1]);
  const tangent = mul(t, 1 / length(t));
  c.normal = response(c, n);
  c.u = response(c, tangent);
  c.v = response(c, cross(n, tangent));
  c.mass = 1 / dot(n, c.normal.dv);
  const uu = dot(c.u.u, c.u.dv), vv = dot(c.v.u, c.v.dv), uv = dot(c.u.u, c.v.dv);
  const det = uu * vv - uv * uv;
  c.uu = vv / det;
  c.vv = uu / det;
  c.uv = -uv / det;
  c.mu = Math.sqrt(a.friction * b.friction);
  const vn = speed(c, c.normal);
  c.target = -Math.max(0, gap) / dt;
  c.bias = clamp(-0.25 * (gap + 0.0015) / dt, 0, 2);
  c.correction = 0;
  if (vn < -1 && gap + vn * dt < 0) {
    c.target = Math.max(c.target, -vn * Math.max(a.restitution, b.restitution));
  }
  let nearest, best = 0.08 ** 2;
  for (const prev of old) {
    const d = sub(p, prev.p), d2 = dot(d, d);
    if (!prev.used && d2 < best && dot(n, prev.normal.u) > 0.9) {
      nearest = prev;
      best = d2;
    }
  }
  if (nearest) nearest.used = true;
  const friction = nearest ? add(mul(nearest.u.u, nearest.fx), mul(nearest.v.u, nearest.fy))
    : [0, 0, 0];
  c.force = nearest?.force ?? 0;
  c.fx = dot(c.u.u, friction);
  c.fy = dot(c.v.u, friction);
  return c;
}

function solve(c) {
  const f = Math.max(0, c.force + (c.target - speed(c, c.normal)) * c.mass);
  impulse(c, c.normal, f - c.force);
  c.force = f;
  const u = speed(c, c.u), v = speed(c, c.v);
  let x = c.fx - c.uu * u - c.uv * v, y = c.fy - c.uv * u - c.vv * v;
  const mag = Math.sqrt(x * x + y * y), limit = f * c.mu;
  if (mag > limit) {
    x *= limit / mag;
    y *= limit / mag;
  }
  impulse(c, c.u, x - c.fx);
  impulse(c, c.v, y - c.fy);
  c.fx = x;
  c.fy = y;
}

function advance(b, dt) {
  b.position = add(b.position, mul(add(b.velocity, b.push), dt));
  const q = b.quaternion, w = add(b.angularVelocity, b.turn);
  const dq = add(cross(w, q), mul(w, q[3]));
  dq.push(-dot(w, q));
  const next = add(q, mul(dq, dt * 0.5));
  b.quaternion = mul(next, 1 / Math.hypot(...next));
}

// Depenetration changes the pose without adding kinetic energy.
function separate(c) {
  const {a, b, normal: {u, ra, rb, a: sa, b: sb}} = c;
  const speed = dot(b.push, u) - dot(a.push, u) + dot(b.turn, rb) - dot(a.turn, ra);
  const f = Math.max(0, c.correction + (c.bias - speed) * c.mass);
  const delta = f - c.correction;
  c.correction = f;
  if (!delta) return;
  if (a.inv) kick(a.push, a.turn, -a.inv * delta, u, sa, -delta);
  kick(b.push, b.turn, b.inv * delta, u, sb, delta);
}

export function createSimulation({gravity, bodies: descriptors, staticBoxes}) {
  let index = 0, cache = new Map();
  const fixed = staticBoxes.map(d => prepare(d, index++, false));
  fixed.forEach(geometry);
  const bodies = descriptors.map(d => prepare(d, index++, true));
  function step(dt) {
    for (const b of bodies) {
      geometry(b);
      b.velocity = add(b.velocity, mul(gravity, dt));
      b.push.fill(0);
      b.turn.fill(0);
    }
    const all = [...fixed, ...bodies], next = new Map(), contacts = [];
    for (let j = fixed.length; j < all.length; j++) {
      for (let i = 0; i < j; i++) {
        let a = all[i], b = all[j];
        if (a.radius && !b.radius) [a, b] = [b, a];
        const delta = sub(b.position, a.position);
        if (delta.some((d, k) => Math.abs(d) > a.bounds[k] + b.bounds[k] + skin)) continue;
        const hit = b.radius ? sphere(a, b, delta) : boxes(a, b, delta);
        if (!hit?.points.length) continue;
        const key = a.index + ':' + b.index;
        const old = cache.get(key) ?? [];
        const pair = hit.points.map(p => constraint(a, b, hit.n, p, old, dt));
        contacts.push(...pair);
        next.set(key, pair);
      }
    }
    cache = next;
    for (const c of contacts) {
      impulse(c, c.normal, c.force);
      impulse(c, c.u, c.fx);
      impulse(c, c.v, c.fy);
    }
    const correcting = contacts.filter(c => c.bias > 0);
    for (let i = 0; i < 12; i++) {
      for (const c of contacts) solve(c);
      if (i < 6) for (const c of correcting) separate(c);
    }
    for (const b of bodies) advance(b, dt);
  }
  return {
    bodies, step,
    addBody(d) {
      const b = prepare(d, index++, true);
      bodies.push(b);
      return b;
    },
    removeBody(id) {
      const i = bodies.findIndex(b => b.id === id);
      if (i >= 0) bodies.splice(i, 1);
    },
  };
}

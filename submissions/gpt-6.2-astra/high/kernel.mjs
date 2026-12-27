const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const margin = 0.003;
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
const cross = (a, b) => [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, k) => [a[0]*k, a[1]*k, a[2]*k];
const length = a => Math.sqrt(dot(a, a));
const largest = a => a.indexOf(Math.max(...a));
const clamp = (x, h) => Math.max(-h, Math.min(x, h));

function unit(a) {
  const len = Math.hypot(...a);
  return a.map(x => x / len);
}
function accumulate(a, b, k) {
  for (let i = 0; i < 3; i++) a[i] += b[i] * k;
  return a;
}
const offset = (a, b, k) => accumulate([...a], b, k);
const local = (b, v) => b.axes.map(u => dot(u, v));
const world = (b, v) => b.axes.reduce((r, u, i) => accumulate(r, u, v[i]), [0, 0, 0]);
const span = (b, n) => b.axes.reduce((r, u, i) => r + b.halfExtents[i] * Math.abs(dot(u, n)), 0);

function geometry(b) {
  const q = b.quaternion;
  b.axes = axes.map(u => {
    const t = mul(cross(q, u), 2);
    return accumulate(offset(u, t, q[3]), cross(q, t), 1);
  });
  b.bounds = axes.map(n => b.radius || span(b, n));
}

function sphereContact(a, b, emit) {
  // A sphere uses the same distance query with a point core and a radius.
  const p = local(a, sub(b.position, a.position)), h = a.halfExtents || [0, 0, 0];
  const outside = p.map((x, i) => x - clamp(x, h[i])), dist = length(outside);
  const gaps = p.map((x, i) => Math.abs(x) - h[i]), i = largest(gaps);
  const n = dist ? world(a, mul(outside, 1/dist)) : mul(a.axes[i], p[i] < 0 ? -1 : 1);
  const gap = (dist || gaps[i]) - (a.radius || 0) - b.radius;
  if (gap < margin) emit(n, offset(b.position, n, -b.radius - gap/2), gap);
}

// Clip the incident face against the four sides of the reference face.
function faceContacts(ref, inc, i, n, emit) {
  const alignment = local(inc, n), j = largest(alignment.map(Math.abs));
  const edge = k => mul(inc.axes[k], inc.halfExtents[k]);
  const center = offset(inc.position, edge(j), alignment[j] > 0 ? -1 : 1);
  const u = edge((j+1)%3), v = edge((j+2)%3);
  let poly = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([x, y]) => offset(offset(center, u, x), v, y));
  for (const k of [(i+1)%3, (i+2)%3]) for (const sign of [-1, 1]) {
    const axis = mul(ref.axes[k], sign), plane = dot(axis, ref.position) + ref.halfExtents[k];
    const clipped = [];
    for (let s = 0; s < poly.length; s++) {
      const p = poly[s], q = poly[(s+1)%poly.length];
      const x = dot(axis, p) - plane, y = dot(axis, q) - plane;
      if (x <= 0) clipped.push(p);
      if (x*y < 0) clipped.push(offset(p, sub(q, p), x/(x-y)));
    }
    poly = clipped;
  }
  for (const p of poly) {
    const gap = dot(n, sub(p, ref.position)) - ref.halfExtents[i];
    if (gap < margin) emit(offset(p, n, -gap/2), gap);
  }
}
function boxContacts(a, b, emit) {
  const d = sub(b.position, a.position);
  // Six face normals followed by the nine edge-pair normals.
  const normals = a.axes.concat(b.axes, a.axes.flatMap(u => b.axes.map(v => cross(u, v))));
  let best = -Infinity, n, feature;
  for (let k = 0; k < normals.length; k++) {
    const len = length(normals[k]);
    if (len < 1e-6) continue;
    const axis = mul(normals[k], 1/len), t = dot(axis, d);
    const gap = Math.abs(t) - span(a, axis) - span(b, axis);
    if (gap > margin) return;
    if (gap > best + (k < 6 ? 1e-7 : 0.0005)) {
      best = gap;
      n = t < 0 ? mul(axis, -1) : axis;
      feature = k;
    }
  }
  if (feature < 6) {
    const first = feature < 3;
    faceContacts(first ? a : b, first ? b : a, feature%3, first ? n : mul(n, -1),
      (p, gap) => emit(n, p, gap));
  } else {
    // The support edges cross when projected along the separating axis.
    function edgeCenter(body, k, sign) {
      const p = [...body.position];
      body.axes.forEach((u, s) => {
        if (s !== k) accumulate(p, u, Math.sign(dot(u, n)) * sign * body.halfExtents[s]);
      });
      return p;
    }
    const i = Math.floor((feature-6)/3), j = feature%3;
    const p = edgeCenter(a, i, 1), q = edgeCenter(b, j, -1);
    const tangent = cross(b.axes[j], n);
    const t = dot(sub(q, p), tangent) / dot(a.axes[i], tangent);
    emit(n, offset(offset(p, a.axes[i], clamp(t, a.halfExtents[i])), n, best/2), best);
  }
}

// Precompute each body's angular response to a unit impulse along a constraint.
function arm(b, p, n) {
  const torque = cross(sub(p, b.position), n);
  const spin = world(b, local(b, torque).map((x, i) => x * b.inverseInertia[i]));
  return {b, torque, spin, mobility: b.im + dot(torque, spin)};
}
function row(a, b, p, n, impulse) {
  const left = arm(a, p, n), right = arm(b, p, n);
  return {left, right, n, mass: 1/(left.mobility + right.mobility), impulse};
}
const speed = (arm, n) => dot(arm.b.velocity, n) + dot(arm.b.angularVelocity, arm.torque);
const relative = r => speed(r.right, r.n) - speed(r.left, r.n);
function apply(arm, n, k) {
  if (!arm.b.im) return;
  accumulate(arm.b.velocity, n, k * arm.b.im);
  accumulate(arm.b.angularVelocity, arm.spin, k);
}
function push(r, k) {
  apply(r.left, r.n, -k);
  apply(r.right, r.n, k);
}
function solve(r, target, lo, hi) {
  const next = Math.max(lo, Math.min(hi, r.impulse + (target - relative(r)) * r.mass));
  push(r, next - r.impulse);
  r.impulse = next;
}

export function createSimulation(config) {
  let serial = 0, cache = new Map();
  function body(d) {
    const im = d.mass ? 1/d.mass : 0, h = d.halfExtents;
    const b = {quaternion: [0, 0, 0, 1], velocity: [0, 0, 0], angularVelocity: [0, 0, 0],
      ...structuredClone(d), im, serial: serial++};
    b.inverseInertia = axes.map((_, i) => h ? 3*im/(h[(i+1)%3]**2 + h[(i+2)%3]**2) : 2.5*im/d.radius**2);
    geometry(b);
    return b;
  }
  const fixed = config.staticBoxes.map(body), bodies = config.bodies.map(body);
  function advance(dt) {
    for (const b of bodies) accumulate(b.velocity, config.gravity, dt);
    const all = fixed.concat(bodies), fresh = new Map();
    for (let i = fixed.length; i < all.length; i++) for (let j = 0; j < i; j++) {
      let a = all[j], b = all[i];
      if (a.bounds.some((h, k) => Math.abs(a.position[k] - b.position[k]) > h + b.bounds[k] + margin)) continue;
      if (a.radius && !b.radius) [a, b] = [b, a];
      const key = a.serial + ',' + b.serial, old = cache.get(key) || [], patch = [];
      const friction = Math.sqrt(a.friction * b.friction);
      const collide = b.radius ? sphereContact : boxContacts;
      collide(a, b, (n, p, gap) => {
        const match = old.findIndex(c => length(sub(c.p, p)) < 0.05 && dot(c.normal.n, n) > 0.95);
        const last = match < 0 ? null : old.splice(match, 1)[0];
        const t = unit(cross(n, Math.abs(n[0]) < 0.8 ? axes[0] : axes[1]));
        const normal = row(a, b, p, n, last?.normal.impulse || 0);
        const x = row(a, b, p, t, last?.x.impulse || 0);
        const y = row(a, b, p, cross(n, t), last?.y.impulse || 0);
        let target = gap > 0 ? -gap/dt : Math.min(3, 0.18 * Math.max(0, -gap-0.001)/dt);
        const closing = relative(normal);
        if (closing < -1) target = Math.max(target, -closing * Math.max(a.restitution, b.restitution));
        patch.push({normal, x, y, target, friction, p});
      });
      if (patch.length) fresh.set(key, patch);
    }
    cache = fresh;
    const contacts = [...cache.values()].flat();
    for (const c of contacts) for (const r of [c.normal, c.x, c.y]) push(r, r.impulse);
    for (let iter = 0; iter < 8; iter++) for (const c of contacts) {
      solve(c.normal, c.target, 0, Infinity);
      const limit = c.normal.impulse * c.friction;
      solve(c.x, 0, -limit, limit);
      solve(c.y, 0, -limit, limit);
    }
    for (const b of bodies) {
      accumulate(b.position, b.velocity, dt);
      const q = b.quaternion, w = b.angularVelocity;
      const dq = [...offset(cross(w, q), w, q[3]), -dot(w, q)];
      b.quaternion = unit(q.map((x, i) => x + dt/2 * dq[i]));
      geometry(b);
    }
  }
  return {
    bodies,
    addBody(d) {
      const b = body(d);
      bodies.push(b);
      return b;
    },
    removeBody(id) {
      const i = bodies.findIndex(b => b.id === id);
      if (i >= 0) bodies.splice(i, 1);
    },
    step(dt) {
      const speed = bodies.reduce((v, b) => Math.max(v, length(b.velocity)), 0);
      const count = Math.min(16, Math.max(1, Math.ceil(speed * dt / 0.25)));
      for (let i = 0; i < count; i++) advance(dt/count);
    }
  };
}

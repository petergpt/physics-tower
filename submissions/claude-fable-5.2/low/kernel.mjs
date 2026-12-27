const MARGIN = 0.03;
const SUBSTEPS = 4;
const ITERATIONS = 4;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const mad = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const len = (a) => Math.sqrt(dot(a, a));
const rotate = (q, v, t = cross(q, v)) => mad(mad(v, t, 2 * q[3]), cross(q, t), 2);
const extent = (b, n) => b.h.reduce((s, h, i) => s + h * Math.abs(dot(b.ax[i], n)), 0);
function inc(a, b, s) {
  a[0] += b[0] * s;
  a[1] += b[1] * s;
  a[2] += b[2] * s;
}
let serial = 0;
function make(d) {
  const b = { quaternion: [0, 0, 0, 1], velocity: [0, 0, 0], ...structuredClone(d) };
  b.angularVelocity ||= [0, 0, 0];
  b.key = serial++;
  b.h = b.halfExtents || [0, 0, 0];
  b.r = b.radius || 0;
  b.im = 1 / (b.mass || Infinity);
  b.ii = b.h.map((_, i) => b.im / (0.4 * b.r ** 2 + (dot(b.h, b.h) - b.h[i] ** 2) / 3));
  return b;
}
function clipEdges(x, y, n, add, id) {
  const face = dot(y.position, n) - extent(y, n) + MARGIN;
  for (let e = 0; e < 12; e++) {
    const i = e >> 2;
    let p = mad(mad(x.position, n, MARGIN), x.ax[i], -x.h[i]);
    p = mad(p, x.ax[(i + 1) % 3], x.h[(i + 1) % 3] * (e & 1 ? 1 : -1));
    p = mad(p, x.ax[(i + 2) % 3], x.h[(i + 2) % 3] * (e & 2 ? 1 : -1));
    let t0 = 0;
    let t1 = 1;
    for (let k = 0; k < 3; k++) {
      const o = dot(p, y.ax[k]) - dot(y.position, y.ax[k]);
      const slope = dot(x.ax[i], y.ax[k]) * 2 * x.h[i] || 1e-12;
      const u = (-y.h[k] - o) / slope;
      const w = (y.h[k] - o) / slope;
      t0 = Math.max(t0, Math.min(u, w));
      t1 = Math.min(t1, Math.max(u, w));
    }
    for (const t of t0 <= t1 ? [t0, t1] : []) {
      const q = mad(p, x.ax[i], 2 * x.h[i] * t);
      add(mad(q, n, -MARGIN), face - dot(q, n), id + e * 2 + (t === t1));
    }
  }
}
function collide(a, b, add) {
  const d = mad(b.position, a.position, -1);
  if (b.r) {
    const clamp = (q, ax, i) => mad(q, ax, Math.max(-a.h[i], Math.min(a.h[i], dot(d, ax))));
    const q = a.ax.reduce(clamp, a.position);
    const gap = mad(b.position, q, -1);
    const n = dot(gap, gap) > 1e-12 ? gap : d;
    const s = len(gap) - a.r - b.r;
    if (s < MARGIN) add(mad(q, n, a.r / len(n)), s, scale(n, 1 / len(n)), 0);
    return;
  }
  let best = -Infinity;
  let n;
  for (let i = 0; i < 15; i++) {
    const j = (i - (i % 3)) / 3;
    const axis = j < 1 ? a.ax[i] : j < 2 ? b.ax[i - 3] : cross(a.ax[i % 3], b.ax[j - 2]);
    const l = len(axis);
    const s = (Math.abs(dot(d, axis)) - extent(a, axis) - extent(b, axis)) / l - (i > 5) * 0.01;
    if (l > 1e-3 && s > MARGIN) return;
    if (l > 1e-3 && s > best) {
      best = s;
      n = scale(axis, Math.sign(dot(d, axis)) / l);
    }
  }
  const pts = [];
  const push = (p, s, id) => {
    if (s > MARGIN / 2 || pts.some((q) => len(mad(p, q, -1)) < 0.01)) return;
    pts.push(p);
    add(p, s, n, id);
  };
  clipEdges(a, b, n, push, 0);
  clipEdges(b, a, scale(n, -1), push, 50);
}
export function createSimulation(config) {
  const statics = config.staticBoxes.map(make);
  const bodies = config.bodies.map(make);
  let contacts = new Map();
  const relVel = (c, i) =>
    dot(c.dir[i], c.b.velocity) -
    dot(c.dir[i], c.a.velocity) +
    dot(c.rb[i], c.b.angularVelocity) -
    dot(c.ra[i], c.a.angularVelocity);
  const apply = (c, i, j) => {
    inc(c.a.velocity, c.dir[i], -j * c.a.im);
    inc(c.a.angularVelocity, c.ja[i], -j);
    inc(c.b.velocity, c.dir[i], j * c.b.im);
    inc(c.b.angularVelocity, c.jb[i], j);
  };
  const arm = (b, p, d) => cross(mad(p, b.position, -1), d);
  const spin = (b, t) => b.ax.reduce((s, ax, i) => mad(s, ax, dot(ax, t) * b.ii[i]), [0, 0, 0]);
  function step(dt) {
    const h = dt / SUBSTEPS;
    const all = statics.concat(bodies);
    const old = contacts;
    contacts = new Map();
    for (const b of all) b.ax = b.ii.map((_, i) => rotate(b.quaternion, [+!i, i & 1, i >> 1]));
    const pairs = all.flatMap((a, k) => all.slice(k + 1).map((b) => [a, b]));
    for (const [a, b] of pairs) {
      const add = (p, s, n, id) => {
        const t = cross(n, Math.abs(n[0]) < 0.7 ? [1, 0, 0] : [0, 1, 0]);
        const c = { a, b, s, dir: [n, scale(t, 1 / len(t)), cross(n, scale(t, 1 / len(t)))] };
        c.mu = Math.sqrt(a.friction * b.friction);
        c.acc = old.get((id += (a.key * 1e4 + b.key) * 100))?.acc || [0, 0, 0];
        c.ra = c.dir.map((d) => arm(a, p, d));
        c.rb = c.dir.map((d) => arm(b, p, d));
        c.ja = c.ra.map((r) => spin(a, r));
        c.jb = c.rb.map((r) => spin(b, r));
        c.k = c.dir.map((_, i) => a.im + b.im + dot(c.ra[i], c.ja[i]) + dot(c.rb[i], c.jb[i]));
        c.bounce = Math.max(0, -relVel(c, 0) - 1) * Math.max(a.restitution, b.restitution);
        contacts.set(id, c);
      };
      if (a.im + b.im) collide(a, b, add);
    }
    const list = [...contacts.values()];
    for (let n = 0; n < SUBSTEPS; n++) {
      for (const b of bodies) inc(b.velocity, config.gravity, h);
      for (const c of list) for (let i = 0; i < 3; i++) apply(c, i, c.acc[i]);
      for (let m = 0; m < ITERATIONS; m++) {
        for (const c of list) {
          for (let i = 0; i < 3; i++) {
            const push = Math.max(c.bounce, Math.min(3, (-c.s - 0.005) * 20));
            const goal = i ? 0 : c.s > 0 ? -c.s / h : push;
            const cap = i ? c.mu * c.acc[0] : Infinity;
            const j = c.acc[i] + (goal - relVel(c, i)) / c.k[i];
            apply(c, i, -c.acc[i] + (c.acc[i] = Math.max(i ? -cap : 0, Math.min(cap, j))));
          }
        }
      }
      for (const c of list) c.s += relVel(c, 0) * h;
      for (const b of bodies) {
        const q = b.quaternion;
        const w = b.angularVelocity;
        const dq = [...mad(cross(w, q), w, q[3]), -dot(w, q)];
        inc(b.position, b.velocity, h);
        b.quaternion = q.map((v, i) => (v + (dq[i] * h) / 2) / Math.sqrt(dot(q, q) + q[3] ** 2));
      }
    }
  }
  const addBody = (d) => bodies[bodies.push(make(d)) - 1];
  const removeBody = (id) => bodies.forEach((b, i) => b.id === id && bodies.splice(i, 1));
  return { bodies, step, addBody, removeBody };
}

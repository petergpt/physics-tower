// Rigid-body kernel: warm-started sequential impulses, 2 substeps per step, SAT box contacts.
const M = 0.01; // contacts exist within this distance (speculative: inactive until closing)
const add = (a, b, k = 1) => a.map((v, i) => v + k * b[i]);
const axpy = (y, k, x) => ((y[0] += k * x[0]), (y[1] += k * x[1]), (y[2] += k * x[2]));
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) =>
  a.map((_, i) => a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3]);
const clamp = (v, h) => Math.max(-h, Math.min(h, v));
const rot = (u, v) => u.reduce((s, x, i) => add(s, x, v[i]), [0, 0, 0]); // local -> world
const loc = (u, v) => u.map(x => dot(x, v)); // world -> local
const axes = ([x, y, z, w]) => [
  [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
  [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
  [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)],
];
const span = (b, n) => b.h.reduce((s, x, i) => s + x * Math.abs(dot(b.u[i], n)), 0);
const near = (a, b) => a.e.every((v, k) => Math.abs(a.position[k] - b.position[k]) < v + b.e[k]);
const sgn = v => (v < 0 ? -1 : 1);
const mix = (a, b, k) => (a[k] + b[k]) / 2;
// rotate a body by the small rotation vector t
const turn = (b, t) => {
  const q = b.quaternion, v = add(cross(t, q), t, q[3]);
  const r = [q[0] + v[0] / 2, q[1] + v[1] / 2, q[2] + v[2] / 2, q[3] - dot(t, q) / 2];
  b.u = axes((b.quaternion = r.map(x => x / Math.hypot(...r))));
};
// simulation body: inverse mass w, inverse inertia I (body frame), core half extents h, margin r.
// Boxes get a 0.5 mm collision skin so the supplied 0.001 layer gaps are the resting state.
const make = b => {
  const [x, y, z] = b.halfExtents || Array(3).fill(b.radius * 0.775), w = b.mass ? 1 / b.mass : 0;
  const I = [y * y + z * z, x * x + z * z, x * x + y * y].map(v => (3 * w) / v);
  const o = { ...b, w, I, u: axes(b.quaternion), r: b.radius || 0 };
  o.h = [x, y, z].map(v => (b.radius ? 0 : v + 5e-4));
  for (const k of ['position', 'quaternion', 'velocity', 'angularVelocity'])
    o[k] = [...(b[k] || [0, 0, 0])];
  return o;
};
// out(A, B, pointOnA, pointOnB, normalAtoB): penetrating when (pa - pb).n > 0
const ball = (A, B, out) => {
  const l = loc(A.u, add(B.position, A.position, -1)), q = l.map((v, k) => clamp(v, A.h[k]));
  const dv = add(l, q, -1), d = Math.hypot(...dv);
  if (d >= A.r + B.r + M) return;
  const m = d ? dv.map(v => v / d) : [0, 1, 0], n = rot(A.u, m);
  out(A, B, add(A.position, rot(A.u, add(q, m, A.r))), add(B.position, n, -B.r), n);
};
const boxes = (A, B, out) => {
  const t = add(B.position, A.position, -1);
  let X, Y, i, g, E;
  let best = Infinity;
  const face = (P, Q, s) =>
    P.u.forEach((L, k) => {
      const o = P.h[k] + span(Q, L) - Math.abs(s * dot(t, L));
      if (o < best - 1e-3) [best, X, Y, i, g] = [o, P, Q, k, sgn(s * dot(t, L))];
    });
  face(A, B, 1);
  face(B, A, -1);
  if (best > 0.03)
    A.u.forEach((a, p) =>
      B.u.forEach((b, q) => {
        const c = cross(a, b), l = Math.hypot(...c), L = c.map(v => v / l);
        const o = span(A, L) + span(B, L) - Math.abs(dot(t, L));
        if (l > 0.05 && o * 1.05 < best) [best, E, g] = [o, [p, q, L], sgn(dot(t, L))];
      })
    );
  if (best < -M) return;
  if (E) {
    // edge-edge: one contact at the closest points of the two support edges
    const [p, q, L] = E, n = L.map(v => v * g);
    const ctr = (P, s, k) =>
      P.u.reduce((c, u, m) => (m === k ? c : add(c, u, s * sgn(dot(u, n)) * P.h[m])), P.position);
    const ua = A.u[p], ub = B.u[q], ca = ctr(A, 1, p), cb = ctr(B, -1, q), r = add(ca, cb, -1);
    const bb = dot(ua, ub), f = dot(ub, r);
    const s = clamp((bb * f - dot(ua, r)) / (1 - bb * bb), A.h[p]);
    return out(A, B, add(ca, ua, s), add(cb, ub, clamp(f + s * bb, B.h[q])), n);
  }
  // face contact: clip the incident face of Y against the side planes of X's reference face
  const c = loc(X.u, add(Y.position, X.position, -1)), w = Y.u.map(u => loc(X.u, u));
  const j = [0, 1, 2].reduce((m, k) => (Math.abs(w[k][i]) > Math.abs(w[m][i]) ? k : m));
  const f = w[j][i] * g > 0 ? -1 : 1, [k, l] = [(j + 1) % 3, (j + 2) % 3];
  let poly = [1, -1, -1, 1].map((p, z) =>
    add(add(add(c, w[j], f * Y.h[j]), w[k], p * Y.h[k]), w[l], (1 - 2 * (z >> 1)) * Y.h[l]));
  for (let m = 0; m < 3; m++)
    for (const s of m === i ? [] : [-1, 1])
      poly = poly.flatMap((p, z) => {
        const r = poly[(z + 1) % poly.length];
        const [a, b] = [p, r].map(v => s * v[m] - (X.h[m] + M));
        const cut = a * b < 0 ? [add(p, add(r, p, -1), a / (a - b))] : [];
        return [...(a <= 0 ? [p] : []), ...cut];
      });
  const n = X.u[i].map(v => v * g), pb = p => add(X.position, rot(X.u, p));
  poly.forEach(p => out(X, Y, add(pb(p), n, X.h[i] - g * p[i]), pb(p), n));
};
// constraint row along direction d: impulse j (warm-started); friction rows are bounded by parent f
const rv = ({ a, b, d, ja, jb }) =>
  dot(d, b.velocity) - dot(d, a.velocity) + dot(jb, b.angularVelocity) - dot(ja, a.angularVelocity);
const apply = ({ a, b, d, ia, ib }, l) => {
  axpy(a.velocity, -l * a.w, d);
  axpy(a.angularVelocity, -l, ia);
  axpy(b.velocity, l * b.w, d);
  axpy(b.angularVelocity, l, ib);
};
const row = (a, b, pa, pb, d, f, m) => {
  const ja = cross(add(pa, a.position, -1), d), jb = cross(add(pb, b.position, -1), d);
  const ia = a.W.map(r => dot(r, ja)), ib = b.W.map(r => dot(r, jb));
  return { a, b, d, ja, jb, ia, ib, k: a.w + b.w + dot(ja, ia) + dot(jb, ib), tv: 0, f, m, j: 0 };
};
const solve = r => {
  const hi = r.f ? r.m * r.f.j : Infinity;
  const j = Math.max(r.f ? -hi : 0, Math.min(hi, r.j + (r.tv - rv(r)) / r.k));
  apply(r, j - r.j);
  r.j = j;
};
// narrow phase for a pair (skipped if both static or bounding boxes are apart)
const hit = (a, b, out) =>
  (a.w || b.w) && near(a, b) && (a.r ? ball(b, a, out) : b.r ? ball(a, b, out) : boxes(a, b, out));
// position-only push of body b along d by distance l (w = inverse-inertia row); adds no velocity
const push = (b, w, d, l) => (axpy(b.position, l * b.w, d), turn(b, w.map(v => l * v)));
export function createSimulation({ gravity, bodies, staticBoxes }) {
  let cache = new Map();
  const walls = staticBoxes.map(s => make({ ...s, mass: 0, quaternion: [0, 0, 0, 1] }));
  const live = bodies.map(make);
  const substep = h => {
    for (const b of live) axpy(b.velocity, h, gravity);
    const all = [...walls, ...live], rows = [], old = cache;
    cache = new Map();
    for (const b of all) {
      b.e = b.h.reduce((s, x, i) => add(s, b.u[i].map(Math.abs), x), [b.r, b.r, b.r]);
      b.W = [0, 1, 2].map(i => b.u.reduce((s, u, k) => add(s, u, b.I[k] * u[i]), [0, 0, 0]));
    }
    const emit = (a, b, pa, pb, n) => {
      const c = cross(n, Math.abs(n[0]) < 0.6 ? [1, 0, 0] : [0, 1, 0]), set = [];
      const t = c.map(v => v / Math.hypot(...c)), key = a.id + ',' + b.id;
      for (const d of [n, t, cross(n, t)])
        set.push(row(a, b, pa, pb, d, set[0], mix(a, b, 'friction')));
      const vn = rv(set[0]), s = -dot(add(pa, pb, -1), n);
      const l = (0.4 * Math.min(0.2, Math.max(0, -s - 0.005))) / set[0].k;
      set[0].tv = vn < -0.5 ? -mix(a, b, 'restitution') * vn : s > 0 ? -s / h : 0;
      if (l) (push(a, set[0].ia, n, -l), push(b, set[0].ib, n, l));
      const prev = (old.get(key) || []).find(p => Math.hypot(...add(p.pw, pa, -1)) < 0.05);
      if (prev) set.forEach((r, q) => (r.j = prev[q].j));
      set.pw = pa;
      (cache.get(key) || cache.set(key, []).get(key)).push(set);
      rows.push(...set);
    };
    all.forEach((a, i) => all.slice(i + 1).forEach(b => hit(a, b, emit)));
    // warm starts are applied only now: every row must first read its pre-solve approach speed
    rows.forEach(r => apply(r, r.j));
    for (let it = 0; it < 12; it++) rows.forEach(solve);
    for (const b of live) {
      axpy(b.position, h, b.velocity);
      turn(b, b.angularVelocity.map(v => v * h));
      if (b.r) axpy(b.angularVelocity, -3 * h, b.angularVelocity); // rolling resistance
    }
  };
  return {
    bodies: live,
    step: dt => [...Array(2)].forEach(() => substep(dt / 2)),
    addBody: d => live[live.push(make(d)) - 1],
    removeBody: id => live.forEach((b, i) => b.id === id && live.splice(i, 1)),
  };
}

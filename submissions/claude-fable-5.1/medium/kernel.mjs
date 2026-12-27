const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const len = a => Math.sqrt(dot(a, a));
const unit = (a, l = Math.hypot(...a)) => a.map(x => x / l);
const rot = (q, v) => {
  const u = q.slice(0, 3), t = cross(u, v).map(x => 2 * x);
  return add(add(v, t, q[3]), cross(u, t));
};
const E = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
// Surface sample lattice of a unit box: corners, edge midpoints and face points.
const S = [-1, 0, 1];
const GRID = [-1, -.5, 0, .5, 1].flatMap(i => S.flatMap(j => S.map(k => [i, j, k])))
  .filter(p => p.some(x => Math.abs(x) === 1));
// World-space inverse inertia applied to a vector.
const iw = (b, v) => b.ax.reduce((s, a, i) => add(s, a, dot(a, v) * b.ii[i]), [0, 0, 0]);
const ext = (X, u) => X.radius ?? X.halfExtents.reduce((s, h, i) => s + h * Math.abs(dot(X.ax[i], u)), 0);
const clamp = (x, h) => Math.max(-h, Math.min(h, x));
// Centre of the box edge along axis k that lies furthest along s * n.
const edge = (X, k, n, s) =>
  X.ax.reduce((p, a, i) => (i === k ? p : add(p, a, s * X.halfExtents[i] * Math.sign(dot(a, n)))), X.position);

function make(d, id) {
  const b = {id, shape: 'box', quaternion: [0, 0, 0, 1], velocity: [0, 0, 0], angularVelocity: [0, 0, 0], ...d};
  for (const k of ['position', 'quaternion', 'velocity', 'angularVelocity']) b[k] = [...b[k]];
  const h = b.halfExtents;
  b.im = b.mass ? 1 / b.mass : 0;
  b.ii = [0, 1, 2].map(i => (h ? 3 * b.im / (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2) : 2.5 * b.im / b.radius ** 2));
  b.pts = b.mass && h ? GRID.map(p => p.map((x, i) => x * h[i])) : [];
  b.R = h ? Math.hypot(...h) : b.radius;
  return b;
}

export function createSimulation(config) {
  const statics = config.staticBoxes.map((d, i) => make(d, 'static' + i));
  const bodies = config.bodies.map(d => make(d));
  let warm = new Map(), cs;
  const con = (a, b, p, n, depth, key) => {
    const t = unit(cross(n, Math.abs(n[0]) < .6 ? E[0] : E[1])), w = warm.get(key) ?? [0, 0, 0];
    const rows = [n, t, cross(n, t)].map((d, i) => {
      const ca = cross(add(p, a.position, -1), d), cb = cross(add(p, b.position, -1), d), ia = iw(a, ca), ib = iw(b, cb);
      return {d, ca, cb, ia, ib, l: w[i], k: 1 / (a.im + b.im + dot(ca, ia) + dot(cb, ib))};
    });
    cs.push({a, b, depth, key, rows, mu: Math.sqrt(a.friction * b.friction), e: Math.max(a.restitution, b.restitution)});
  };
  const vel = ({a, b}, r) => dot(a.velocity, r.d) + dot(a.angularVelocity, r.ca) - dot(b.velocity, r.d) - dot(b.angularVelocity, r.cb);
  const inc = (v, d, s) => (v[0] += d[0] * s, v[1] += d[1] * s, v[2] += d[2] * s);
  const push = ({a, b}, r, x) => {
    inc(a.velocity, r.d, x * a.im), inc(a.angularVelocity, r.ia, x);
    inc(b.velocity, r.d, -x * b.im), inc(b.angularVelocity, r.ib, -x);
  };
  // Points of P inside (margin-expanded) box Q, pushed out of Q along n.
  const inside = (P, Q, n, m) => P.wp.forEach((p, k) => {
    const l = add(p, Q.position, -1);
    if (Q.ax.every((a, i) => Math.abs(dot(a, l)) < Q.halfExtents[i] + m))
      con(P, Q, p, n, dot(Q.position, n) + ext(Q, n) - dot(p, n), P.id + '|' + Q.id + '|' + k);
  });
  // Separating-axis test picks the contact normal, sampled surface points supply the manifold.
  const boxes = (A, B, m) => {
    const d = add(A.position, B.position, -1);
    let best = Infinity, n, e;
    [...A.ax, ...B.ax, ...A.ax.flatMap(a => B.ax.map(b => cross(a, b)))].forEach((u, i) => {
      if (len(u) < 1e-3) return;
      u = unit(u);
      const o = ext(A, u) + ext(B, u) - Math.abs(dot(d, u)) + (i > 5 ? .01 : 0);
      if (o < best) [best, n, e] = [o, dot(d, u) < 0 ? u.map(x => -x) : u, i - 6];
    });
    if (best < -m) return;
    inside(A, B, n, m), inside(B, A, n.map(x => -x), m);
    if (e < 0) return;
    // Edge-edge: closest points of the two supporting edges.
    const i = e / 3 | 0, j = e % 3, ua = A.ax[i], ub = B.ax[j], pa = edge(A, i, n, -1), pb = edge(B, j, n, 1);
    const r = add(pa, pb, -1), c = dot(ua, ub), s = clamp((c * dot(ub, r) - dot(ua, r)) / (1 - c * c), A.halfExtents[i]);
    const p = add(pa, ua, s), q = add(pb, ub, clamp(dot(ub, add(p, pb, -1)), B.halfExtents[j]));
    con(A, B, p, n, dot(add(q, p, -1), n), A.id + '|' + B.id + '|e');
  };
  const sphere = (S, B, m) => {
    const d = add(S.position, B.position, -1);
    const q = B.radius ? add(B.position, d, B.radius / len(d))
      : B.ax.reduce((q, a, i) => add(q, a, clamp(dot(d, a), B.halfExtents[i])), B.position);
    const v = add(S.position, q, -1), l = len(v);
    if (l < S.radius + m) con(S, B, q, l > 1e-9 ? v.map(x => x / l) : unit(d), S.radius - l, S.id + '|' + B.id);
  };
  return {
    bodies,
    addBody: d => bodies[bodies.push(make(d)) - 1],
    removeBody: id => bodies.splice(bodies.findIndex(b => b.id === id) >>> 0, 1),
    step(dt) {
      const all = [...statics, ...bodies];
      for (const b of bodies) b.velocity = add(b.velocity, config.gravity, dt);
      for (const b of all) {
        b.ax = E.map(e => rot(b.quaternion, e));
        b.wp = b.pts.map(p => b.ax.reduce((s, a, i) => add(s, a, p[i]), b.position));
      }
      cs = [];
      all.forEach((A, i) => all.slice(i + 1).forEach(B => {
        const m = .02 + dt * (len(add(A.velocity, B.velocity, -1))
          + A.R * len(A.angularVelocity) + B.R * len(B.angularVelocity));
        if ((A.im || B.im) && len(add(A.position, B.position, -1)) < A.R + B.R + m)
          A.radius ? sphere(A, B, m) : B.radius ? sphere(B, A, m) : boxes(A, B, m);
      }));
      for (const c of cs) {
        const v = vel(c, c.rows[0]);
        c.target = c.depth < 0 ? c.depth / dt : .2 * Math.max(0, c.depth - .005) / dt;
        if (v < -1 && v * dt < c.depth) c.target = Math.max(c.target, -c.e * v);
      }
      for (const c of cs) c.rows.forEach(r => push(c, r, r.l));
      for (let it = 0; it < 20; it++) for (const c of cs) for (let i = 0; i < 3; i++) {
        const r = c.rows[i], lim = c.mu * c.rows[0].l;
        const x = r.l - (vel(c, r) - (i ? 0 : c.target)) * r.k, l = i ? clamp(x, lim) : Math.max(0, x);
        push(c, r, l - r.l);
        r.l = l;
      }
      warm = new Map(cs.map(c => [c.key, c.rows.map(r => r.l)]));
      for (const b of bodies) {
        const w = b.angularVelocity, q = b.quaternion, h = dt / 2;
        const n = [...add(add(q.slice(0, 3), w, q[3] * h), cross(w, q), h), q[3] - h * dot(w, q)];
        b.position = add(b.position, b.velocity, dt);
        b.quaternion = unit(n);
      }
    },
  };
}

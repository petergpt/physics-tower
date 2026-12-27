const E = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], M = 0.02, N = 2, ITER = 4;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) =>
  [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const mad = (a, b, s = 1) => a.map((x, i) => x + b[i] * s);
const sub = (a, b) => mad(a, b, -1);
const acc = (a, b, s) => ((a[0] += b[0] * s), (a[1] += b[1] * s), (a[2] += b[2] * s));
const norm = (v, l = Math.hypot(...v)) => v.map((x) => x / l);
const rot = (q, v, t = cross(q, v).map((x) => 2 * x)) => mad(mad(v, t, q[3]), cross(q, t));
const proj = (b, u) => b.ax.reduce((s, a, k) => s + b.halfExtents[k] * Math.abs(dot(a, u)), 0);
const iw = (b, v) => b.Iw.map((r) => dot(r, v));
const axis = (u, v, c = cross(u, v), l = Math.hypot(...c)) => (l > 1e-6 ? c.map((x) => x / l) : u);
const corner = (b, n, s, h = b.halfExtents) =>
  b.ax.reduce((p, e, k) => mad(p, e, k === s ? 0 : Math.sign(dot(n, e)) * h[k]), b.position);
const prep = (b) => {
  b.ax = E.map((e) => rot((b.quaternion ||= [0, 0, 0, 1]), e));
  b.ext = E.map((e) => b.radius || proj(b, e));
  b.Iw = E.map((_, i) => E.map((_, j) => b.ax.reduce((s, a, k) => s + b.ii[k] * a[i] * a[j], 0)));
  return (b.V = [b.velocity, b.angularVelocity, [0, 0, 0], [0, 0, 0]]), b;
};
const make = (d, i) => {
  const m = d.mass || Infinity, h = d.halfExtents;
  const b = { id: 'f' + i, velocity: [0, 0, 0], angularVelocity: [0, 0, 0], ...d, im: 1 / m };
  b.ii = h ? h.map((x) => 3 / m / (dot(h, h) - x * x)) : E.map(() => 2.5 / m / d.radius ** 2);
  return prep(b);
};
const relv = (c, D, p) =>
  dot(c.a.V[p], D.u) + dot(c.a.V[p + 1], D.wa) - dot(c.b.V[p], D.u) - dot(c.b.V[p + 1], D.wb);
const apply = (c, D, dl, p) => {
  acc(c.a.V[p], D.u, dl * c.a.im), acc(c.a.V[p + 1], D.ta, dl);
  acc(c.b.V[p], D.u, -dl * c.b.im), acc(c.b.V[p + 1], D.tb, -dl);
};

export function createSimulation(cfg) {
  const g = cfg.gravity, fixed = cfg.staticBoxes.map(make), bodies = cfg.bodies.map(make);
  let C, h, W = new Map();
  const contact = (a, b, p, n, d, key) => {
    const ra = sub(p, a.position), rb = sub(p, b.position), old = W.get(key) || [0, 0, 0];
    const t = norm(cross(n, Math.abs(n[1]) < 0.9 ? E[1] : E[0]));
    const dirs = [n, t, cross(n, t)].map((u, i) => {
      const wa = cross(ra, u), wb = cross(rb, u), ta = iw(a, wa), tb = iw(b, wb), l = [old[i], 0];
      return { u, wa, wb, ta, tb, l, m: 1 / (a.im + b.im + dot(wa, ta) + dot(wb, tb)) };
    });
    const c = { a, b, dirs, key, mu: (a.friction * b.friction) ** 0.5 }, pen = Math.min(d, 0) / h;
    const v = relv(c, dirs[0], 0), r = Math.max(a.restitution, b.restitution);
    c.bias = [v < -1 ? Math.max(-v * r, pen) : pen, Math.min(Math.max(d - 0.005, 0) / (5 * h), 1)];
    C.push(c);
  };
  const bb = (a, b) => {
    const d = sub(a.position, b.position), key = a.id + '|' + b.id;
    const axes = [...a.ax, ...b.ax, ...a.ax.flatMap((u) => b.ax.map((v) => axis(u, v)))];
    const o = axes.map((u, i) => proj(a, u) + proj(b, u) - Math.abs(dot(d, u)) + (i > 5) / 100);
    const bi = o.indexOf(Math.min(...o)), lo = o[bi] - (bi > 5) / 100, u = axes[bi];
    if (lo < -M) return;
    const n = u.map((x) => (dot(d, u) < 0 ? -x : x));
    if (bi > 5) {
      const i = ((bi - 6) / 3) | 0, j = (bi - 6) % 3, e1 = a.ax[i], e2 = b.ax[j];
      const pa = corner(a, n.map((x) => -x), i), r = sub(pa, corner(b, n, j)), c = dot(e1, e2);
      const s = (c * dot(r, e2) - dot(r, e1)) / (1 - c * c), hi = a.halfExtents[i];
      return contact(a, b, mad(pa, e1, Math.max(-hi, Math.min(hi, s))), n, lo, key);
    }
    const [R, I, nr] = bi < 3 ? [a, b, n.map((x) => -x)] : [b, a, n], k = bi % 3;
    const hR = R.halfExtents, hI = I.halfExtents, al = I.ax.map((e) => Math.abs(dot(e, nr)));
    const ki = al.indexOf(Math.max(...al)), [i1, i2] = [0, 1, 2].filter((x) => x !== ki);
    const ci = mad(I.position, I.ax[ki], -Math.sign(dot(I.ax[ki], nr)) * hI[ki]);
    const f1 = I.ax[i1].map((x) => x * hI[i1]), f2 = I.ax[i2].map((x) => x * hI[i2]);
    let poly = [1, -1].flatMap((s1) => [s1, -s1].map((s2) => mad(mad(ci, f1, s1), f2, s2)));
    for (const m of [0, 1, 2].filter((x) => x !== k)) for (const sg of [1, -1]) {
      const f = (p) => hR[m] - sg * dot(sub(p, R.position), R.ax[m]);
      poly = poly.flatMap((p, i, P) => {
        const q = P[(i + 1) % P.length], u = f(p), w = f(q);
        return [p, mad(p, sub(q, p), u / (u - w))].filter((_, j) => (j ? u * w < 0 : u >= 0));
      });
    }
    poly.forEach((p, i) => {
      const dep = hR[k] - dot(sub(p, R.position), nr);
      if (dep > -M) contact(a, b, p, n, dep, key + i);
    });
  };
  const sb = (s, b) => {
    const he = b.halfExtents, p = b.ax.map((a) => dot(a, sub(s.position, b.position)));
    const c = p.map((x, k) => Math.max(-he[k], Math.min(he[k], x)));
    const f = p.map((x, k) => he[k] - Math.abs(x)), k = f.indexOf(Math.min(...f));
    if (f[k] >= 0) c[k] = Math.sign(p[k] || 1) * he[k];
    const dl = sub(p, c), dist = (f[k] >= 0 ? -1 : 1) * (Math.hypot(...dl) || 1e-9);
    const n = rot(b.quaternion, dl).map((x) => x / dist), d = s.radius - dist;
    if (d > -M) contact(s, b, mad(s.position, n, -s.radius), n, d, s.id + b.id);
  };
  const ss = (a, b) => {
    const dv = sub(a.position, b.position), l = Math.hypot(...dv), d = a.radius + b.radius - l;
    if (d > -M) contact(a, b, mad(a.position, dv, -a.radius / l), norm(dv), d, a.id + b.id);
  };
  const solve = () => {
    for (const c of C) for (const D of c.dirs) apply(c, D, D.l[0], 0);
    for (let i = 0; i < 2 * ITER; i++) for (const c of C) c.dirs.forEach((D, k) => {
      const j = +(i >= ITER), hi = k ? c.mu * c.dirs[0].l[0] : Infinity, v = relv(c, D, 2 * j);
      if (j && k) return;
      const l = Math.min(Math.max(D.l[j] + (k ? -v : c.bias[j] - v) * D.m, k ? -hi : 0), hi);
      apply(c, D, l - D.l[j], 2 * j), (D.l[j] = l);
    });
    W = new Map(C.map((c) => [c.key, c.dirs.map((D) => D.l[0])]));
  };
  const step = (dt) => {
    h = dt / N;
    for (let s = 0; s < N; s++) {
      C = [];
      for (const b of bodies) acc(b.velocity, g, h), prep(b);
      const all = [...bodies, ...fixed];
      for (let i = 0; i < bodies.length; i++) for (let j = i + 1; j < all.length; j++) {
        const a = all[i], b = all[j], d = sub(a.position, b.position);
        if (d.some((x, k) => Math.abs(x) > a.ext[k] + b.ext[k] + M)) continue;
        a.radius ? (b.radius ? ss(a, b) : sb(a, b)) : b.radius ? sb(b, a) : bb(a, b);
      }
      solve();
      for (const b of bodies) {
        const q = b.quaternion, w = mad(b.V[1], b.V[3]);
        acc(b.position, mad(b.V[0], b.V[2]), h);
        b.quaternion = norm(mad(q, [...mad(cross(w, q), w, q[3]), -dot(w, q)], h / 2));
      }
    }
  };
  const addBody = (d) => bodies[bodies.push(make(d)) - 1];
  const removeBody = (id) => bodies.splice(bodies.findIndex((b) => b.id === id) >>> 0, 1);
  return { bodies, step, addBody, removeBody };
}

// Rigid-body kernel: substepped sequential impulses with soft contacts, warm starting,
// a relax pass, restitution and a bottom-up split-impulse position correction.
// Contacts come from SAT box-box clipping manifolds and closest-point sphere tests.
const E = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const X = ([a, b, c], [d, e, f]) => [b * f - c * e, c * d - a * f, a * e - b * d]; // cross
const ma = (p, u, s) => p.map((x, i) => x + u[i] * s); // p + s u
const sc = (a, s) => a.map((x) => x * s);
const inc = (y, s, x) => ((y[0] += s * x[0]), (y[1] += s * x[1]), (y[2] += s * x[2])); // y += s x
const cl = (x, h) => Math.max(-h, Math.min(h, x));
const nm = (a, t = 0, l = Math.hypot(...a)) => sc(a, l > t ? 1 / l : 0); // unit vector
// Body: x position, v velocity, w angular velocity, h half extents, im inverse mass,
// J local inverse inertia diagonal; per step R axes, e AABB half extents, I world inverse inertia.
const make = (d, list, b = { radius: 0, ...d, h: d.halfExtents || [0, 0, 0] }, h = b.h) => {
  b.J = h.map((x) => (b.im = 1 / d.mass || 0) / ((dot(h, h) - x * x) / 3 + 0.4 * b.radius ** 2));
  (b.x = b.position), (b.v = b.velocity ||= [0, 0, 0]), (b.w = b.angularVelocity ||= [0, 0, 0]);
  return list.push(b) && b;
};
const refresh = (b, q = b.quaternion || [0, 0, 0, 1]) => (
  (b.R = E.map((e, i, _, t = sc(X(q, e), 2)) => ma(ma(e, X(q, t), 1), t, q[3]))),
  (b.e = E.map((e) => H(b, e) + b.radius)),
  (b.I = E.map((e, r) => E.map((f, c) => dot(b.J, b.R.map((u) => u[r] * u[c]))))), b);
const speed = (b) => Math.hypot(...b.v) + (Math.hypot(...b.h) + b.radius) * Math.hypot(...b.w);
const H = (B, L) => dot(B.h, B.R.map((u) => Math.abs(dot(u, L)))); // half extent along L
// support vertex of B along g * n
const sv = (B, n, g) => B.R.reduce((p, u, k) => ma(p, u, g * B.h[k] * Math.sign(dot(u, n))), B.x);
const cpb = (B, x) => B.R.reduce((p, u, i) => ma(p, u, cl(dot(u, x) - dot(u, B.x), B.h[i])), B.x);
// closest point on line (p, u) to line (q, v)
const cp = (p, u, q, v, a = ma(p, q, -1), b = dot(u, v)) =>
  ma(p, u, (b * dot(v, a) - dot(u, a)) / (1 - b * b));
// Sutherland-Hodgman clip of polygon P against half space dot(p, u) <= o
const clip = (P, u, o, d = P.map((p) => dot(p, u) - o)) =>
  P.flatMap((p, k, Q, j = (k + 1) % Q.length) => [p, ma(p, ma(Q[j], p, -1), d[k] / (d[k] - d[j]))]
    .filter((q, i) => (i ? d[k] * d[j] < 0 : d[k] <= 0)));
// Contact: a, b bodies; n normal from a to b; p point; s separation (< 0 inside)
const edge = (A, B, n, s, u, v, p = sv(A, n, 1), q = sv(B, n, -1)) =>
  ({ a: A, b: B, n, s: s + 0.01, p: sc(ma(cp(p, u, q, v), cp(q, v, p, u), 1), 0.5) });
const box = (A, B, m, d = ma(B.x, A.x, -1)) => {
  const ax = A.R.concat(B.R, A.R.flatMap((u) => B.R.map((v) => nm(X(u, v), 0.3))));
  const S = ax.map((L, i) => (Math.abs(dot(d, L)) - H(A, L) - H(B, L) - (i > 5) / 100) / dot(L, L));
  const bi = S.indexOf(Math.max(...S)), n = sc(ax[bi], Math.sign(dot(d, ax[bi]) || 1));
  if (bi > 5) return S[bi] > m ? [] : [edge(A, B, n, S[bi], A.R[(bi / 3 - 2) | 0], B.R[bi % 3])];
  const [R, I, f] = bi < 3 ? [A, B, n] : [B, A, sc(n, -1)]; // reference and incident boxes
  const [, j1, j2] = [0, 1, 2].sort((p, q) => Math.abs(dot(I.R[q], f)) - Math.abs(dot(I.R[p], f)));
  let P = [1, 1, -1, -1].map((x, k) => sv(I, ma(ma(f, I.R[j1], x), I.R[j2], k % 3 ? -1 : 1), -1));
  for (const [u, k] of R.R.flatMap((u, k) => [[u, k], [sc(u, -1), k]]))
    P = clip(P, u, dot(R.x, u) + R.h[k] + (dot(u, f) > 0.5) * m);
  return P.map((p) => ({ a: A, b: B, n, s: dot(ma(p, R.x, -1), f) - R.h[bi % 3], p }));
};
const sph = (S, B, m, v = ma(cpb(B, S.x), S.x, -1), s = Math.hypot(...v) - S.radius - B.radius) =>
  s < m ? [{ a: S, b: B, n: nm(v), s, p: ma(S.x, nm(v), S.radius + s / 2) }] : [];
const narrow = (A, B, m) => (A.radius ? sph(A, B, m) : B.radius ? sph(B, A, m) : box(A, B, m));
// Solver: c.d directions (normal, 2 tangents); per side s: c.r[s][k] = r x d,
// c.w[s][k] = I^-1 (r x d), c.m[s][k] mass terms; c.l accumulated impulses.
const vel = (c, k) =>
  dot(c.d[k], c.b.v) - dot(c.d[k], c.a.v) + dot(c.r[1][k], c.b.w) - dot(c.r[0][k], c.a.w);
const em = (c, k, lo) => 1 / ((lo != c.a) * c.m[0][k] + (lo != c.b) * c.m[1][k] || 1 / 0);
const push = (c, k, l, lo) =>
  (lo != c.a && (inc(c.a.v, -l * c.a.im, c.d[k]), inc(c.a.w, -l, c.w[0][k])),
  lo != c.b && (inc(c.b.v, l * c.b.im, c.d[k]), inc(c.b.w, l, c.w[1][k])));
const bump = (c, k, l) => (push(c, k, l - c.l[k]), (c.l[k] = l));
const prepare = (c, O, t = nm(X(c.n, Math.abs(c.n[0]) < 0.6 ? E[0] : E[1]))) => {
  c.d = [c.n, t, X(c.n, t)];
  c.r = [c.a, c.b].map((x) => c.d.map((d) => X(ma(c.p, x.x, -1), d)));
  c.w = c.r.map((u, s) => u.map((v) => (s ? c.b : c.a).I.map((r) => dot(r, v))));
  c.m = c.r.map((u, s) => u.map((v, k) => (s ? c.b : c.a).im + dot(v, c.w[s][k])));
  c.mu = (c.a.friction * c.b.friction) ** 0.5;
  c.vr = vel(c, 0) < -1 ? Math.max(c.a.restitution, c.b.restitution) * vel(c, 0) : 0;
  const o = O?.find((o) => Math.hypot(...ma(o.p, c.p, -1)) < 0.02); // warm start source
  c.l = c.d.map((d) => (o ? o.l.reduce((s, l, k) => s + l * dot(o.d[k], d), 0) : 0));
};
// soft contact (60 Hz, damping ratio 10, push-out <= 3 m/s) with speculative margin
const solve = (c, h, bias, w = 377 * h, ms = bias && c.s <= 0 ? 1 - 1 / (1 + w * (20 + w)) : 1) => {
  [1, 2].forEach((k) => bump(c, k, cl(c.l[k] - vel(c, k) * em(c, k), c.mu * c.l[0])));
  const vb = c.s > 0 ? c.s / h : ms < 1 ? Math.max((377 / (20 + w)) * c.s, -3) : c.vr;
  bump(c, 0, Math.max(ms * (c.l[0] - em(c, 0) * (vel(c, 0) + vb)), 0));
};
// position correction on pseudo velocities; a supported lower body stays put
const fix = (c, h, lo = c.n[1] > 0.5 ? c.a : c.n[1] < -0.5 ? c.b : null) =>
  c.s < -5e-3 && push(c, 0, Math.max(0, -em(c, 0, lo) * (vel(c, 0) + (c.s + 5e-3) * 0.7 / h)), lo);
const integrate = (b, h, q = b.quaternion, d = sc(b.w, h / 2)) =>
  (inc(b.x, h, b.v), (b.quaternion = nm([...ma(ma(X(d, q), q, 1), d, q[3]), q[3] - dot(d, q)])));
export function createSimulation(config) {
  const bodies = config.bodies.map((d) => make(d, []));
  const statics = config.staticBoxes.map((d, i) => make({ id: i, ...d }, []));
  const cache = new Map(); // last contact list by body pair
  const pair = (A, B, dt, v = speed(A) + speed(B), m = 0.02 + dt * v, key = A.id + '|' + B.id) => {
    if (!A.e.every((e, k) => Math.abs(A.x[k] - B.x[k]) < e + B.e[k] + m)) return [];
    const O = cache.get(key), cs = O && v < 1e-6 ? O : narrow(A, B, m);
    cs == O || cs.forEach((c) => prepare(c, O));
    return cache.set(key, cs) && cs;
  };
  const step = (dt, h = dt / 4, L = [...bodies, ...statics].map((b) => refresh(b))) => {
    const C = bodies.flatMap((A, i) => L.slice(i + 1).flatMap((B) => pair(A, B, dt)));
    C.sort((x, y) => Math.round(x.p[1] * 2) - Math.round(y.p[1] * 2));
    for (let k = 0; k < 4; k++) {
      bodies.forEach((b) => inc(b.v, h, config.gravity));
      C.forEach((c) => (push(c, 0, c.l[0]), push(c, 1, c.l[1]), push(c, 2, c.l[2])));
      C.forEach((c) => solve(c, h, true));
      C.forEach((c) => (c.s += vel(c, 0) * h));
      bodies.forEach((b) => integrate(b, h));
      C.forEach((c) => solve(c, h, false));
      bodies.forEach((b) => ([b.v, b.w, b.vs, b.ws] = [[0, 0, 0], [0, 0, 0], b.v, b.w]));
      C.forEach((c) => fix(c, h));
      C.forEach((c) => (c.s += vel(c, 0) * h));
      bodies.forEach((b) => (integrate(b, h), ([b.v, b.w] = [b.vs, b.ws])));
    }
  };
  const removeBody = (id, i = bodies.findIndex((b) => b.id == id)) => i < 0 || bodies.splice(i, 1);
  return { bodies, step, addBody: (d) => make(d, bodies), removeBody };
}

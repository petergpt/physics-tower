const add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const len = (a) => Math.hypot(...a);
const axes = ([x, y, z, w]) => [
  [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],
  [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)],
  [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)],
];
const F = [-1, 1];

function make(d, stat) {
  const h = d.halfExtents, m = stat ? Infinity : d.mass;
  const b = { ...d, position: [...d.position], quaternion: [...(d.quaternion ?? [0, 0, 0, 1])],
    velocity: [...(d.velocity ?? [0, 0, 0])], angularVelocity: [...(d.angularVelocity ?? [0, 0, 0])], im: 1 / m, rest: 0 };
  b.ii = h ? [0, 1, 2].map((i) => 3 / (m * (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2))) : Array(3).fill(2.5 / (m * d.radius ** 2));
  b.bound = h ? len(h) : d.radius;
  if (h) b.pts = [-1, -0.5, 0, 0.5, 1].flatMap((x) => F.flatMap((y) => F.map((z) => [x * h[0], y * h[1], z * h[2]])));
  return b;
}

export function createSimulation(config) {
  const statics = config.staticBoxes.map((s) => make(s, true)), g = config.gravity;
  const bodies = config.bodies.map((d) => make(d));
  const local = (B, p) => { const r = add(p, B.position, -1); return [dot(B.R[0], r), dot(B.R[1], r), dot(B.R[2], r)]; };
  const world = (B, q) => add(add(add(B.position, B.R[0], q[0]), B.R[1], q[1]), B.R[2], q[2]);
  const Iw = (B, x) => B.R.reduce((s, a, i) => add(s, a, B.ii[i] * dot(a, x)), [0, 0, 0]);
  const inBox = (B, q) => {
    let k = -1, d = Infinity;
    for (let i = 0; i < 3; i++) { const e = B.halfExtents[i] - Math.abs(q[i]); if (e < 0) return null; if (e < d) (d = e), (k = i); }
    return { n: B.R[k].map((v) => v * Math.sign(q[k] || 1)), d };
  };
  function collide(A, B, out) {
    if (len(add(A.position, B.position, -1)) > A.bound + B.bound) return;
    const push = (p, n, d, a = A, b = B) => out.push({ a, b, p, n, d });
    if (A.radius && B.radius) {
      const r = add(A.position, B.position, -1), l = len(r), d = A.radius + B.radius - l;
      if (d > 0) push(add(B.position, r, B.radius / l), r.map((v) => v / l), d);
    } else if (A.radius || B.radius) {
      const [S, X] = A.radius ? [A, B] : [B, A], q = local(X, S.position);
      const c = q.map((v, i) => Math.max(-X.halfExtents[i], Math.min(X.halfExtents[i], v)));
      const r = add(q, c, -1), l = len(r);
      let n, d;
      if (l > 1e-9) { if (l >= S.radius) return; n = X.R.reduce((s, a, i) => add(s, a, r[i] / l), [0, 0, 0]); d = S.radius - l; }
      else ({ n, d } = inBox(X, q)), (d += S.radius);
      push(world(X, c), n, d, S, X);
    } else for (const [P, Q] of [[A, B], [B, A]]) for (const f of local(Q, P.position).some((v, i) => Math.abs(v) > Q.halfExtents[i] + P.bound) ? [] : P.pts) {
      const p = world(P, f), h = inBox(Q, local(Q, p));
      if (h) push(p, h.n, h.d, P, Q);
    }
  }
  const row = (c, d) => {
    const ja = cross(c.ra, d), jb = cross(c.rb, d), ia = Iw(c.a, ja), ib = Iw(c.b, jb);
    return { d, ja, jb, ia, ib, j: 0, k: 1 / (c.a.im + c.b.im + dot(ja, ia) + dot(jb, ib)) };
  };
  const rel = ({ a, b }, r) => dot(r.d, a.velocity) - dot(r.d, b.velocity) + dot(r.ja, a.angularVelocity) - dot(r.jb, b.angularVelocity);
  const apply = ({ a, b }, r, target, lo, hi) => {
    const j = Math.max(lo, Math.min(hi, r.j + (target - rel({ a, b }, r)) * r.k)), dj = j - r.j;
    r.j = j;
    for (let i = 0; i < 3; i++) {
      a.velocity[i] += r.d[i] * dj * a.im; a.angularVelocity[i] += r.ia[i] * dj;
      b.velocity[i] -= r.d[i] * dj * b.im; b.angularVelocity[i] -= r.ib[i] * dj;
    }
  };
  function sub(h) {
    for (const B of [...bodies, ...statics]) B.R = axes(B.quaternion);
    for (const B of bodies) B.velocity = add(B.velocity, g, h);
    const cs = [];
    bodies.forEach((A, i) => { for (const B of [...bodies.slice(i + 1), ...statics]) collide(A, B, cs); });
    for (const c of cs) {
      c.ra = add(c.p, c.a.position, -1); c.rb = add(c.p, c.b.position, -1);
      const t = cross(c.n, Math.abs(c.n[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0]), l = len(t);
      c.rows = [c.n, t.map((v) => v / l), cross(c.n, t.map((v) => v / l))].map((d) => row(c, d));
      const vn = rel(c, c.rows[0]);
      c.t = Math.max(vn < -0.5 ? -vn * Math.max(c.a.restitution, c.b.restitution) : 0, Math.min(2, (0.2 * Math.max(0, c.d - 0.002)) / h));
      c.mu = Math.sqrt(c.a.friction * c.b.friction);
    }
    for (let it = 0; it < 10; it++) for (const c of cs) {
      const [n, t1, t2] = c.rows, m = c.mu * n.j;
      apply(c, n, c.t, 0, Infinity); apply(c, t1, 0, -m, m); apply(c, t2, 0, -m, m);
    }
    for (const B of bodies) {
      const slow = len(B.velocity) < 0.015 && len(B.angularVelocity) < 0.05;
      B.rest = slow ? B.rest + h : 0;
      if (B.rest > 0.3) { B.velocity = [0, 0, 0]; B.angularVelocity = [0, 0, 0]; continue; }
      B.position = add(B.position, B.velocity, h);
      const [x, y, z] = B.angularVelocity.map((v) => v * h * 0.5), [qx, qy, qz, qw] = B.quaternion;
      const q = [qx + x * qw + y * qz - z * qy, qy + y * qw + z * qx - x * qz, qz + z * qw + x * qy - y * qx, qw - x * qx - y * qy - z * qz];
      const l = len([...q.slice(0, 3), q[3]]);
      B.quaternion = q.map((v) => v / l);
    }
  }
  return {
    bodies,
    step(dt) { for (let i = 0; i < 2; i++) sub(dt / 2); },
    addBody(d) { const b = make(d); bodies.push(b); return b; },
    removeBody(id) { const i = bodies.findIndex((b) => b.id === id); if (i >= 0) bodies.splice(i, 1); },
    dispose() { bodies.length = 0; },
  };
}

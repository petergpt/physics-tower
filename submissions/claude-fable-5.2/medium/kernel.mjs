// Rigid-body kernel: SAT + edge clipping for boxes, closest-point test for spheres, and a
// warm-started sequential-impulse solver over contact rows (one normal and two friction rows).
const PASSES = 2, ITERATIONS = 6, MARGIN = 0.006, PUSH = 20;
const AXES = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const mad = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const sub = (a, b) => mad(a, b, -1);
const len = (a) => Math.sqrt(dot(a, a));
const rotate = (q, v, t = cross(q, v)) => mad(mad(v, t, 2 * q[3]), cross(q, t), 2);
const world = (b, l) => b.R.reduce((s, x, i) => mad(s, x, l[i]), b.position);
const local = (b, p) => b.R.map((x) => dot(x, sub(p, b.position)));
const extent = (b, n) => b.R.reduce((s, x, i) => s + b.h[i] * Math.abs(dot(x, n)), 0);
const spin = (b, t) => b.R.reduce((s, x, i) => mad(s, x, dot(x, t) * b.iI[i]), [0, 0, 0]);
const speed = (r) =>
  dot(r.n, r.b.velocity) - dot(r.n, r.a.velocity) + dot(r.jb, r.b.angularVelocity) - dot(r.ja, r.a.angularVelocity);

function setImpulse(r, j) {
  for (let i = 0; i < 3; i++) {
    r.a.velocity[i] -= r.n[i] * (j - r.j) * r.a.im;
    r.a.angularVelocity[i] -= r.ia[i] * (j - r.j);
    r.b.velocity[i] += r.n[i] * (j - r.j) * r.b.im;
    r.b.angularVelocity[i] += r.ib[i] * (j - r.j);
  }
  r.j = j;
}

export function createSimulation(config) {
  const init = (b, im, h = b.halfExtents || [0, 0, 0], r = b.radius || 0) =>
    Object.assign(b, { h, r, im, iI: h.map((x) => (3 * im) / (dot(h, h) - x * x + 1.2 * r * r)) });
  const bodies = config.bodies.map((b) => init(b, 1 / b.mass));
  const fixed = config.staticBoxes.map((b) =>
    init({ ...b, quaternion: [0, 0, 0, 1], velocity: [0, 0, 0], angularVelocity: [0, 0, 0] }, 0),
  );
  let h, old, rows = new Map();

  function touch(a, b, p, n, d, key) {
    const ra = sub(p, a.position), rb = sub(p, b.position);
    const t = cross(n, AXES[+(Math.abs(n[0]) > 0.7)]), u = t.map((x) => x / len(t));
    let top;
    [n, u, cross(n, u)].forEach((n, i) => {
      const ja = cross(ra, n), jb = cross(rb, n), ia = spin(a, ja), ib = spin(b, jb);
      const k = a.im + b.im + dot(ja, ia) + dot(jb, ib), warm = old.get(key + i)?.j || 0;
      const r = { a, b, n, ja, jb, ia, ib, k, warm, top, j: 0 };
      const v = speed(r), bounce = -v * Math.max(a.restitution, b.restitution);
      r.target = i ? 0 : v < Math.min(-1, d / h) ? bounce : Math.min(d / h, PUSH * Math.max(0, d - MARGIN));
      rows.set(key + i, r);
      top ||= r;
    });
  }

  // Sphere against the box core shrunk by s and re-inflated, so deep overlaps keep a normal.
  function sphereContact(a, b, key) {
    const s = Math.min(0.1, b.h[1]);
    const q = world(b, local(b, a.position).map((x, i) => Math.max(s - b.h[i], Math.min(b.h[i] - s, x))));
    const n = sub(q, a.position), l = len(n), d = a.r + b.r + s - l;
    if (l && d > -a.r) touch(a, b, mad(a.position, n, a.r / l), n.map((x) => x / l), d, key);
  }

  function boxContact(a, b, key) {
    const c = sub(b.position, a.position);
    let best = Infinity, n;
    for (let i = 0; i < 15; i++) {
      const x = i < 3 ? a.R[i] : i < 6 ? b.R[i - 3] : cross(a.R[i % 3], b.R[(i / 3 - 2) | 0]);
      const l = len(x), s = dot(x, c), o = (extent(a, x) + extent(b, x) - Math.abs(s) + 1e-9) / l;
      if (o < -MARGIN) return;
      if (o < best) [best, n] = [o, x.map((v) => (v * Math.sign(s)) / l)];
    }
    // Clip every edge of each box against the other (inflated) box; keep the clipped ends.
    for (const [p, q, s] of [[a, b, 1], [b, a, -1]])
      for (let e = 0; e < 12; e++) {
        const k = e >> 2, l = p.h.map((x, i) => ((e >> ((i + 2 - k) % 3)) & 1 ? -x : x));
        const o = local(q, world(p, l)), dir = q.R.map((x) => dot(x, p.R[k]) * -2 * l[k]);
        const cut = o.map((x, i) => [-1, 1].map((v) => (v * (q.h[i] + MARGIN) - x) / dir[i]));
        const t0 = Math.max(0, ...cut.map((c) => Math.min(...c))), t1 = Math.min(1, ...cut.map((c) => Math.max(...c)));
        if (t0 <= t1)
          for (const t of [t0, t1])
            if (t % 1 ? s > 0 : !k) {
              const w = world(q, mad(o, dir, t)), d = s * dot(sub(w, q.position), n) + extent(q, n);
              touch(a, b, w, n, d, key + 3 * (e * 4 + s + (t == t1) + 1));
            }
      }
  }

  return {
    bodies,
    step(dt) {
      for (let pass = 0; pass < PASSES; pass++) {
        const all = fixed.concat(bodies);
        [h, old, rows] = [dt / PASSES, rows, new Map()];
        for (const b of all) {
          const q = b.quaternion, w = b.angularVelocity;
          const u = [...mad(mad(q, w, (h / 2) * q[3]), cross(w, q), h / 2), q[3] - (h / 2) * dot(w, q)];
          b.quaternion = u.map((x) => x / Math.hypot(...u));
          b.position = mad(b.position, b.velocity, h);
          b.R = AXES.map((v) => rotate(b.quaternion, v));
          b.velocity = mad(b.velocity, config.gravity, b.im ? h : 0);
        }
        all.forEach((a, i) =>
          all.slice(0, i).forEach((b, j) => {
            const key = (i * 1e3 + j) * 144;
            a.r ? sphereContact(a, b, key) : b.r ? sphereContact(b, a, key) : boxContact(a, b, key);
          }),
        );
        for (let i = 0; i <= ITERATIONS; i++)
          for (const r of rows.values()) {
            const limit = r.top ? r.top.j * Math.sqrt(r.a.friction * r.b.friction) : Infinity;
            const j = Math.min(limit, r.j + (r.target - speed(r)) / r.k);
            setImpulse(r, i ? Math.max(r.top ? -limit : 0, j) : r.warm);
          }
      }
    },
    addBody: (b) => bodies[bodies.push(init(b, 1 / b.mass)) - 1],
    removeBody: (id) => bodies.splice(0, bodies.length, ...bodies.filter((b) => b.id !== id)),
  };
}

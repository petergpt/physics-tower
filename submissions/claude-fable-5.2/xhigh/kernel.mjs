// Rigid-body kernel: boxes and spheres, edge-clipping contacts, sequential impulses.
const O = [0, 0, 0];
// Sum of two dot products, mostly used on 6-component [linear, angular] vectors.
const dot = (p, q, r = O, s = O) =>
  p.reduce((t, x, i) => t + x * q[i] + r[i] * s[i], 0);
const mul = (j, m) => j.map((x, i) => x * m[i]);
// Apply impulse s along Jacobian j to velocity u of a body with inverse masses m.
const add = (u, j, m, s) => j.forEach((x, i) => (u[i] += x * m[i] * s));
const mad = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const cross = (a, b) =>
  [1, 2, 0].map((j) => a[j] * b[(j + 1) % 3] - a[(j + 1) % 3] * b[j]);
// Rotate v by unit quaternion q (s = 1) or by its inverse (s = -1).
const rot = (q, v, s = 1, t = cross(q, v)) =>
  mad(mad(v, t, 2 * s * q[3]), cross(q, t), 2);
// Inverse moment of inertia per unit mass about the axis with half extent x.
const inv = (h, r, x) => 3 / (dot(h, h) - x * x + 1.2 * r * r);
export function createSimulation(config) {
  // A body is a box of half extents h inflated by radius r (sphere: h = 0, box: r = 0).
  // u = [world linear velocity, body-frame angular velocity], m = matching inverse
  // masses (zero for static boxes), c = the eight body-frame corners (c[7] = h).
  const init = (d, h = d.halfExtents ?? O, r = d.radius ?? 0) => ({
    ...d,
    r,
    u: [...d.velocity, ...rot(d.quaternion, d.angularVelocity, -1)],
    m: [1, 1, 1, ...h.map((x) => inv(h, r, x))].map((x) => x / d.mass || 0),
    c: [...Array(8).keys()].map((i) => h.map((x, j) => [-x, x][(i >> j) & 1])),
  });
  const still = { quaternion: [0, 0, 0, 1], velocity: O, angularVelocity: O };
  const fixed = config.staticBoxes.map((d, id) => init({ ...still, ...d, id }));
  const bodies = config.bodies.map((d) => init(d));
  const addBody = (d) => bodies[bodies.push(init(d)) - 1];
  const removeBody = (id) =>
    bodies.splice(0, Infinity, ...bodies.filter((b) => b.id != id));
  const step = (dt, all = [...fixed, ...bodies], contacts = new Map()) => {
    // Move with the velocities of the last solve, publish them, then apply gravity;
    // w = world-frame corners.
    for (const b of all) {
      const q = b.quaternion;
      const w = mad(O, b.u.slice(3), dt / 2);
      const p = [...mad(mad(cross(q, w), q, 1), w, q[3]), q[3] - dot(w, q)];
      b.quaternion = p.map((x) => x / Math.hypot(...p));
      b.position = mad(b.position, b.u, dt);
      [b.velocity, b.angularVelocity] = [b.u.slice(0, 3), rot(q, b.u.slice(3))];
      config.gravity.forEach((g, k) => (b.u[k] += b.m[0] && g * dt));
      b.w = b.c.map((c) => mad(b.position, rot(b.quaternion, c), 1));
    }
    // Contacts of a's edges (a sphere has one degenerate edge) with b, in b's frame.
    const hit = (a, b) => {
      // h = b's half extents plus a 2 mm contact margin, v = a's corners, o = overlap
      // of a with b along each axis of b, q = axis of least overlap (the contact axis).
      const h = b.c[7].map((x) => x && x + 0.002);
      const v = a.w.map((w) => rot(b.quaternion, mad(w, b.position, -1), -1));
      const far = (j) => Math.max(...v.map((p) => p[j]));
      const o = h.map((x, j) => x + far(j) - Math.max(0, v[0][j] + v[7][j]));
      const q = o.indexOf(Math.min(...o));
      for (let i = a.r ? 6 : 0; i < 7 && o[q] > -a.r - b.r; i++)
        for (const k of [1, 2, 4].filter((k) => !(i & k))) {
          // Clip edge v[i] + t d to b grown by both radii; m = midpoint of what is left.
          const d = mad(v[i | k], v[i], -1);
          const lo = d.map((x, j) => (-h[j] - a.r - b.r - v[i][j]) / x);
          const hi = d.map((x, j) => (h[j] + a.r + b.r - v[i][j]) / x);
          const t0 = Math.max(0, ...lo.map((x, j) => Math.min(x, hi[j])));
          const t1 = Math.min(1, ...lo.map((x, j) => Math.max(x, hi[j])));
          const m = mad(v[i], d, (t0 + t1) / 2);
          // Lift m out of b along q by its depth s; g then points from b's surface to m.
          const s = Math.max(0, h[q] - Math.abs(m[q])) + 1e-9;
          m[q] += m[q] < 0 ? -s : s;
          const g = m.map((x, j) => x - Math.max(-h[j], Math.min(h[j], x)));
          // Separation speed that recovers a tenth of the depth beyond a 2 mm slop.
          const push = (0.1 * (a.r + b.r + s - Math.hypot(...g) - 0.002)) / dt;
          if (!(t0 <= t1 && push * dt > -0.0002)) continue;
          // Normal n, tangent f and contact point c in b's frame; ra = a's world arm.
          const n = mad(O, g, 1 / Math.hypot(...g));
          const f = cross(n, Math.abs(n[0]) < 0.6 ? [1, 0, 0] : [0, 1, 0]);
          const c = mad(m, n, -a.r);
          const ra = rot(b.quaternion, mad(mad(c, v[0], -0.5), v[7], -0.5));
          const key = [a.id, b.id, i, k].join();
          const e = (a.restitution + b.restitution) / 2;
          // One normal and two friction rows: Jacobians ja and jb, inverse effective
          // mass K, target speed bias (restitution above 1 m/s) and impulse l, which
          // starts from the same contact's impulse in the previous step.
          const rows = [n, f, cross(n, f)].map((x, k) => {
            const d = rot(b.quaternion, x);
            const ja = [...d, ...rot(a.quaternion, cross(ra, d), -1)];
            const jb = [...mad(O, d, -1), ...cross(x, c)];
            const K = dot(ja, mul(ja, a.m), jb, mul(jb, b.m)) || 1;
            const bias = !k * Math.max(0, push, -e * dot(ja, a.u, jb, b.u) - e);
            return { a, b, ja, jb, K, bias, l: step.old?.get(key)?.[k].l ?? 0 };
          });
          contacts.set(key, rows);
        }
    };
    all.forEach((a) => all.forEach((b) => a != b && hit(a, b)));
    // Projected Gauss-Seidel. Pass 0 replays the previous impulses; passes continue
    // beyond 9 (up to 24) while any impulse still changes a velocity by over 1 cm/s.
    for (let it = 0, n = 9; it < n; it++)
      for (const c of contacts.values())
        c.forEach((r, k) => {
          const m = k ? 0.5 * c[0].l * (r.a.friction + r.b.friction) : Infinity;
          const v = dot(r.ja, r.a.u, r.jb, r.b.u);
          const l = Math.max(k && -m, Math.min(m, r.l + (r.bias - v) / r.K));
          const d = it ? -r.l + (r.l = l) : r.l;
          add(r.a.u, r.ja, r.a.m, d);
          add(r.b.u, r.jb, r.b.m, d);
          if (Math.abs(d) * r.K > 0.01) n = Math.max(n, Math.min(it + 2, 24));
        });
    step.old = contacts;
  };
  return { bodies, step: (dt) => step(dt), addBody, removeBody };
}

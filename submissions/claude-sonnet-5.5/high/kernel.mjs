export function createSimulation({gravity, bodies, staticBoxes}) {
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const cross = (a, b) =>
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const add = (a, b, s = 1) => [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]];
  const acc = (a, b, s) => { for (let i = 3; i--;) a[i] += s * b[i]; };
  const unit = a => a.map(x => x / Math.hypot(...a));
  const mv = (R, v) => R.map(r => dot(r, v));
  const mtv = (R, v) => [0, 1, 2].map(j => R[0][j] * v[0] + R[1][j] * v[1] + R[2][j] * v[2]);
  const iw = (b, v) => mv(b.R, mtv(b.R, v).map((x, i) => x * b.iI[i]));
  const spd = b => Math.hypot(...b.velocity) + b.rb * Math.hypot(...b.angularVelocity);
  let uid = 0, cache = new Map();
  const rot = b => {
    const [x, y, z, w] = b.quaternion;
    b.R = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]];
  };
  // Every body is a (rounded) box: spheres are a box of zero extent with a radius.
  const prep = b => {
    const m = b.mass, r = b.r = b.radius || 0, h = b.h = b.halfExtents || [0, 0, 0];
    b.u = ++uid;
    b.im = m ? 1 / m : 0;
    b.rb = Math.hypot(...h) + r;
    b.iI = !m ? [0, 0, 0] : r ? Array(3).fill(2.5 / (m * r * r))
      : h.map((_, i) => 3 / (m * (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2)));
    b.pts = r ? [[0, 0, 0]] : Array.from({length: 30}, (_, n) =>
      [n % 5 / 2 - 1, (n / 5 | 0) % 2 * 2 - 1, (n / 10 | 0) - 1].map((x, i) => x * h[i]));
    b.z = m ? 0 : 1e9;
    b.velocity ??= [0, 0, 0];
    b.angularVelocity ??= [0, 0, 0];
    b.quaternion ??= [0, 0, 0, 1];
    rot(b);
    b.s = spd(b);
  };
  // Signed distance and local outward normal of B at its local point q; undefined if beyond m.
  const sdf = (B, q, m) => {
    const o = q.map((v, i) => Math.abs(v) - B.h[i]), u = Math.max(...o);
    if (u - B.r > m) return;
    const c = o.map(v => Math.max(v, 0)), l = Math.hypot(...c);
    const n = q.map((v, i) => l ? Math.sign(v) * c[i] / l : o[i] == u ? Math.sign(v) : 0);
    return [(l || u) - B.r, n];
  };
  const vr = (c, r) => dot(c.A.velocity, r.d) - dot(c.B.velocity, r.d)
    + dot(c.A.angularVelocity, r.xa) - dot(c.B.angularVelocity, r.xb);
  const push = (c, r, j) => {
    acc(c.A.velocity, r.d, c.A.im * j);
    acc(c.A.angularVelocity, r.wa, j);
    acc(c.B.velocity, r.d, -c.B.im * j);
    acc(c.B.angularVelocity, r.wb, -j);
  };
  const solve = (c, r, lo, hi, bias = 0) => {
    const j = Math.min(hi, Math.max(lo, r.j + (bias - vr(c, r)) / r.k));
    push(c, r, j - r.j);
    r.j = j;
  };
  const stat = staticBoxes.map(s => (prep(s), s));
  bodies.forEach(prep);
  const sub = dt => {
    const all = bodies.concat(stat), C = [], prev = cache;
    for (const b of bodies) {
      b.zn = 1e9;
      b.d = 0;
      if (b.z < 121) acc(b.velocity, gravity, dt);
    }
    // Contacts: every lattice point of A against the shape of B, with a speculative margin.
    for (const A of bodies) for (const B of all) {
      const mg = .03 + dt * (A.s + (B.s || 0));
      if (A === B || A.z > 120 && B.z > 120) continue;
      if (Math.hypot(...add(A.position, B.position, -1)) > A.rb + B.rb + mg) continue;
      A.zn = Math.min(A.zn, B.z);
      const M = [0, 1, 2].map(i => [0, 1, 2].map(j =>
        B.R[0][i] * A.R[0][j] + B.R[1][i] * A.R[1][j] + B.R[2][i] * A.R[2][j]));
      const t0 = mtv(B.R, add(A.position, B.position, -1));
      A.pts.forEach((p, i) => {
        const s = sdf(B, add(mv(M, p), t0), mg + A.r), d = s && s[0] - A.r;
        if (!s || d > mg) return;
        const n = mv(B.R, s[1]), cp = add(add(A.position, mv(A.R, p)), n, -A.r);
        const ra = add(cp, A.position, -1), rb = add(cp, B.position, -1);
        const t = unit(cross(n, Math.abs(n[0]) > .7 ? [0, 1, 0] : [1, 0, 0]));
        const [rt, ru, rn] = [t, cross(n, t), n].map(d => {
          const xa = cross(ra, d), xb = cross(rb, d), wa = iw(A, xa), wb = iw(B, xb);
          return {d, xa, xb, wa, wb, k: A.im + B.im + dot(xa, wa) + dot(xb, wb), j: 0};
        });
        const c = {A, B, d, rt, ru, rn, key: (A.u * 1e3 + B.u) * 1e3 + i,
          mu: Math.sqrt(A.friction * B.friction), e: Math.max(A.restitution, B.restitution),
          bias: d > 0 ? -d / dt : Math.min(3, .2 * Math.max(0, -d - .005) / dt)};
        A.d = B.d = 1;
        c.vn0 = vr(c, rn);
        (prev.get(c.key) || []).forEach((j, k) => push(c, Object.assign([rt, ru, rn][k], {j}), j));
        C.push(c);
      });
    }
    for (let it = 0; it < 8; it++) for (const c of C) {
      const l = c.mu * c.rn.j;
      solve(c, c.rt, -l, l);
      solve(c, c.ru, -l, l);
      solve(c, c.rn, 0, 1 / 0, c.bias);
    }
    cache = new Map(C.map(c => [c.key, [c.rt.j, c.ru.j, c.rn.j]]));
    for (const c of C) {
      if (c.vn0 < -1 && c.d < .01 && c.rn.j > 0) solve(c, c.rn, 0, 1 / 0, -c.e * c.vn0);
    }
    // Integrate; an island whose bodies were all slow for 120 substeps rests until touched.
    for (const b of bodies) {
      b.z = spd(b) < .1 ? Math.min(b.z, b.zn) + 1 : 0;
      if (b.z > 120) {
        b.velocity.fill(0);
        b.angularVelocity.fill(0);
        continue;
      }
      acc(b.velocity, b.velocity, -b.d * dt / 2);
      acc(b.angularVelocity, b.angularVelocity, -b.d * dt / 2);
      const [x, y, z, w] = b.quaternion, [a, e, f] = b.angularVelocity.map(s => s * dt / 2);
      acc(b.position, b.velocity, dt);
      b.quaternion = unit([x + a * w + e * z - f * y, y + e * w + f * x - a * z,
        z + f * w + a * y - e * x, w - a * x - e * y - f * z]);
      rot(b);
      b.s = spd(b);
    }
  };
  return {
    bodies,
    addBody(b) { bodies.push(b); prep(b); return b; },
    removeBody(id) {
      bodies.splice(bodies.findIndex(b => b.id === id), 1);
      bodies.forEach(b => b.z = 0);
    },
    step(dt) {
      sub(dt / 2);
      sub(dt / 2);
    },
  };
}

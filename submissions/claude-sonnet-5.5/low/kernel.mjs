export function createSimulation(cfg) {
  const A = (a, b, s = 1) => [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]];
  const D = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const X = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const S = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const axes = ([x, y, z, w]) => [
    [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],
    [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)],
    [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)],
  ];
  const mk = (d) => {
    const b = {
      quaternion: [0, 0, 0, 1], velocity: [0, 0, 0], ...d,
      position: [...d.position], v: [...(d.velocity || [0, 0, 0])], w: [...(d.angularVelocity || [0, 0, 0])],
    };
    const m = d.mass, h = d.halfExtents;
    b.im = m ? 1 / m : 0;
    b.ii = !m ? [0, 0, 0] : [0, 1, 2].map((i) => h
      ? 3 / (m * (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2)) : 2.5 / (m * d.radius ** 2));
    b.rad = h ? Math.hypot(...h) : d.radius;
    return b;
  };
  const bodies = cfg.bodies.map(mk);
  const st = cfg.staticBoxes.map(mk);
  const iw = (b, v) => b.R.reduce((s, c, i) => A(s, c, D(c, v) * b.ii[i]), [0, 0, 0]);
  const rad = (b, u) => b.R.reduce((s, c, j) => s + b.halfExtents[j] * Math.abs(D(c, u)), 0);
  const sphere = (a, b) => {
    const P = a.position, r = a.radius, d = A(P, b.position, -1);
    let n, dep;
    if (b.radius) {
      const l = Math.hypot(...d);
      n = S(d, 1 / l); dep = r + b.radius - l;
    } else {
      const l = b.R.map((c) => D(c, d)), h = b.halfExtents;
      const e = l.map((x, i) => x - Math.max(-h[i], Math.min(h[i], x)));
      const dist = Math.hypot(...e);
      if (dist > 0) {
        n = b.R.reduce((s, c, i) => A(s, c, e[i] / dist), [0, 0, 0]); dep = r - dist;
      } else {
        const i = [0, 1, 2].reduce((m, j) => (h[j] - Math.abs(l[j]) < h[m] - Math.abs(l[m]) ? j : m), 0);
        n = S(b.R[i], Math.sign(l[i]) || 1); dep = h[i] - Math.abs(l[i]) + r;
      }
    }
    return dep > 0 ? [{ n: S(n, -1), dep, p: A(P, n, -r) }] : [];
  };
  const boxes = (a, b) => {
    const d = A(b.position, a.position, -1);
    let best = -1e9, ref, inc, n, ri;
    for (const [o, q] of [[a, b], [b, a]]) {
      o.R.forEach((u, i) => {
        const s = Math.sign(D(A(q.position, o.position, -1), u)) || 1;
        const sep = Math.abs(D(d, u)) - rad(a, u) - rad(b, u);
        if (sep > best) { best = sep; ref = o; inc = q; n = S(u, s); ri = i; }
      });
    }
    if (best > 0) return [];
    const k = [0, 1, 2].reduce((m, j) => (Math.abs(D(inc.R[j], n)) > Math.abs(D(inc.R[m], n)) ? j : m), 0);
    const t = -Math.sign(D(inc.R[k], n));
    const [j1, j2] = [(k + 1) % 3, (k + 2) % 3], H = inc.halfExtents;
    const c0 = A(inc.position, inc.R[k], t * H[k]);
    let poly = [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([s1, s2]) =>
      A(A(c0, inc.R[j1], s1 * H[j1]), inc.R[j2], s2 * H[j2]));
    for (const j of [0, 1, 2].filter((x) => x != ri)) {
      for (const s of [1, -1]) {
        const f = (x) => ref.halfExtents[j] - s * D(A(x, ref.position, -1), ref.R[j]), out = [];
        poly.forEach((p, m) => {
          const q = poly[(m + 1) % poly.length], fp = f(p), fq = f(q);
          if (fp >= 0) out.push(p);
          if (fp * fq < 0) out.push(A(p, A(q, p, -1), fp / (fp - fq)));
        });
        poly = out;
      }
    }
    return poly.map((p) => ({ p, dep: ref.halfExtents[ri] - D(A(p, ref.position, -1), n), n: ref == a ? n : S(n, -1) }))
      .filter((c) => c.dep > 0);
  };
  const vel = (b, r) => A(b.v, X(b.w, r));
  const push = (c, J) => {
    const { a, b, ra, rb } = c;
    a.v = A(a.v, J, -a.im); a.w = A(a.w, iw(a, X(ra, J)), -1);
    b.v = A(b.v, J, b.im); b.w = A(b.w, iw(b, X(rb, J)));
  };
  const solve = (c, i, tgt) => {
    const { a, b, ra, rb } = c, u = c.u[i];
    const vn = D(A(vel(b, rb), vel(a, ra), -1), u);
    let l = c.l[i] + (tgt - vn) / c.k[i];
    l = i ? Math.max(-c.mu * c.l[0], Math.min(c.mu * c.l[0], l)) : Math.max(0, l);
    push(c, S(u, l - c.l[i]));
    c.l[i] = l;
  };
  let prev = [];
  const sub = (h) => {
    const all = [...bodies, ...st];
    for (const b of all) b.R = axes(b.quaternion);
    for (const b of bodies) {
      b.v = S(A(b.v, cfg.gravity, h), 1 - 0.1 * h);
      b.w = S(b.w, 1 - 0.5 * h);
    }
    const cs = [];
    all.forEach((a, i) => {
      for (const b of all.slice(i + 1)) {
        if (!(a.im || b.im) || Math.hypot(...A(a.position, b.position, -1)) > a.rad + b.rad) continue;
        const [p, q] = a.radius && !b.radius ? [a, b] : b.radius && !a.radius ? [b, a] : [a, b];
        for (const c of p.radius ? sphere(p, q) : boxes(p, q)) {
          const t1 = X(c.n, Math.abs(c.n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0]);
          const t = S(t1, 1 / Math.hypot(...t1));
          Object.assign(c, {
            a: p, b: q, ra: A(c.p, p.position, -1), rb: A(c.p, q.position, -1),
            mu: Math.sqrt(p.friction * q.friction), u: [c.n, t, X(c.n, t)],
          });
          c.k = c.u.map((u) => p.im + q.im + D(u, X(iw(p, X(c.ra, u)), c.ra)) + D(u, X(iw(q, X(c.rb, u)), c.rb)));
          const vn = D(A(vel(q, c.rb), vel(p, c.ra), -1), c.n);
          const o = prev.find((x) => x.a == p && x.b == q && Math.hypot(...A(x.p, c.p, -1)) < 0.1);
          c.l = o ? [...o.l] : [0, 0, 0];
          push(c, c.u.reduce((s, u, i) => A(s, u, c.l[i]), [0, 0, 0]));
          const e = Math.max(p.restitution, q.restitution);
          c.tgt = Math.max(Math.min(1, 0.1 * Math.max(c.dep - 0.005, 0) / h), vn < -1 ? -e * vn : 0);
          cs.push(c);
        }
      }
    });
    prev = cs;
    for (let it = 0; it < 8; it++) {
      for (const c of cs) {
        solve(c, 0, c.tgt);
        solve(c, 1, 0);
        solve(c, 2, 0);
      }
    }
    for (const b of bodies) {
      b.position = A(b.position, b.v, h);
      const [x, y, z, w] = b.quaternion, [wx, wy, wz] = b.w, k = 0.5 * h;
      const q = [x + k * (w * wx + wy * z - wz * y), y + k * (w * wy + wz * x - wx * z),
        z + k * (w * wz + wx * y - wy * x), w - k * (wx * x + wy * y + wz * z)];
      b.quaternion = q.map((x) => x / Math.hypot(...q));
      b.velocity = b.v;
    }
  };
  return {
    bodies,
    step(dt) { for (let i = 0; i < 2; i++) sub(dt / 2); },
    addBody(d) { const b = mk(d); bodies.push(b); return b; },
    removeBody(id) { const i = bodies.findIndex((b) => b.id == id); if (i >= 0) bodies.splice(i, 1); },
  };
}

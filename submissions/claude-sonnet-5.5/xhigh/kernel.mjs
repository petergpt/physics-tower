const T = [0, 1, 2];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [1, 2, 0].map((j, i) => a[j] * b[3 - i - j] - a[3 - i - j] * b[j]);
const add = (a, b, k = 1) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
const sub = (a, b) => add(a, b, -1);
const comb = (R, c) => R.reduce((s, u, j) => add(s, u, c[j]), [0, 0, 0]);
const norm = (v) => Math.hypot(...v);
const rot = (q, v) => add(add(v, cross(q, v), 2 * q[3]), cross(q, cross(q, v)), 2);
const clip = (P, u, c) =>
  P.flatMap((p, i) => {
    const q = P[(i + 1) % P.length], a = dot(u, p) - c, b = dot(u, q) - c;
    return [a <= 0 && p, a * b < 0 && add(p, sub(q, p), a / (a - b))].filter(Boolean);
  });

export function createSimulation({ gravity, bodies, staticBoxes }) {
  let h, cache = {};
  const prep = (b, e = b.halfExtents ?? [0, 0, 0], r = b.radius ?? 0) => {
    const I = (x) => b.mass * ((dot(e, e) - x * x) / 3 + 0.4 * r * r);
    return Object.assign(b, { e, r, im: 1 / b.mass, ii: e.map((x) => 1 / I(x)) });
  };
  const statics = staticBoxes.map((s, i) => {
    const b = { ...s, id: "S" + i, mass: Infinity, quaternion: [0, 0, 0, 1] };
    return prep(Object.assign(b, { velocity: [0, 0, 0], angularVelocity: [0, 0, 0] }));
  });
  bodies.forEach((b) => prep(b));
  const iI = (b, v) => comb(b.R, b.R.map((u, j) => b.ii[j] * dot(u, v)));
  const manifold = (a, b, M) => {
    const S = a.r ? a : b.r ? b : 0;
    if (S) {
      const O = S === a ? b : a, d = sub(S.position, O.position), l = O.R.map((u) => dot(u, d));
      const v = sub(l, l.map((x, i) => Math.max(-O.e[i], Math.min(O.e[i], x)))), k = norm(v) || 1;
      const n = comb(O.R, v.map((x) => x / k)), s = k - O.r - S.r;
      return s < M ? [{ p: add(S.position, n, -S.r), n: n.map((x) => (S === a ? x : -x)), s }] : [];
    }
    const pr = (B, u) => B.e.reduce((s, x, k) => s + x * Math.abs(dot(u, B.R[k])), 0);
    const [ov, n, R, I, i, e] = [
      ...a.R.map((u, i) => [u, a, b, i]),
      ...b.R.map((u, i) => [u, b, a, i]),
      ...T.flatMap((i) => T.map((j) => [cross(a.R[i], b.R[j]), a, b, i, j])),
    ]
      .map(([u, R, I, i, j]) => {
        const l = norm(u), d = sub(I.position, R.position), n = u.map((x) => (dot(u, d) < 0 ? -x : x) / l);
        return [l < 0.02 ? Infinity : pr(R, n) + pr(I, n) - dot(n, d) + (j === undefined ? 0 : 0.02), n, R, I, i, j];
      })
      .reduce((m, c) => (c[0] < m[0] ? c : m));
    if (ov < -M) return [];
    if (e !== undefined) {
      const E = (B, v, k) => add(B.position, comb(B.R, B.e.map((x, m) => (m == k ? 0 : x * Math.sign(dot(B.R[m], v))))));
      const p1 = E(R, n, i), p2 = E(I, n.map((x) => -x), e), r = sub(p1, p2), q = dot(R.R[i], I.R[e]);
      const t = (q * dot(I.R[e], r) - dot(R.R[i], r)) / (1 - q * q), s = dot(I.R[e], r) + t * q;
      const pa = add(p1, R.R[i], t), pb = add(p2, I.R[e], s);
      return [{ p: add(pa, sub(pb, pa), 0.5), n: n.map((x) => -x), s: 0.02 - ov }];
    }
    const [k, l, j] = [...T].sort((x, y) => Math.abs(dot(I.R[x], n)) - Math.abs(dot(I.R[y], n)));
    const f = add(I.position, I.R[j], I.e[j] * (dot(I.R[j], n) > 0 ? -1 : 1));
    let P = [1, -1].flatMap((x) =>
      [x, -x].map((y) => add(add(f, I.R[k], x * I.e[k]), I.R[l], y * I.e[l])));
    for (const q of T.filter((x) => x != i))
      for (const s of [1, -1]) P = clip(P, R.R[q].map((x) => s * x), s * dot(R.R[q], R.position) + R.e[q]);
    const c0 = dot(n, R.position) + R.e[i];
    return P.map((p) => ({ p, n: n.map((x) => (R === a ? -x : x)), s: dot(n, p) - c0 })).filter((c) => c.s < M);
  };
  const rel = (c, r) =>
    dot(c.a.velocity, r.d) - dot(c.b.velocity, r.d) + dot(c.a.angularVelocity, r.Ta) - dot(c.b.angularVelocity, r.Tb);
  const push = (c, r, j) =>
    T.forEach((i) => {
      c.a.velocity[i] += r.d[i] * j * c.a.im;
      c.b.velocity[i] -= r.d[i] * j * c.b.im;
      c.a.angularVelocity[i] += r.Ia[i] * j;
      c.b.angularVelocity[i] -= r.Ib[i] * j;
    });
  const solve = (c, i) => {
    const r = c.rows[i], lim = c.mu * c.rows[0].j, k = !i && c.v0 > -1;
    const dj = (-(k ? 0.97 : 1) * (rel(c, r) - r.bias)) / r.w - (k ? 0.03 : 0) * r.j;
    const j = Math.min(Math.max(r.j + dj, i ? -lim : 0), i ? lim : Infinity);
    push(c, r, j - r.j);
    r.j = j;
  };
  const contact = (a, b, { p, n, s }, old) => {
    const ra = sub(p, a.position), rb = sub(p, b.position), prev = old.find((o) => norm(sub(o.p, p)) < 0.05);
    const t = cross(n, Math.abs(n[0]) < 0.7 ? [1, 0, 0] : [0, 1, 0]), u = t.map((x) => x / (norm(t) || 1));
    const rows = [n, u, cross(n, u)].map((d, i) => {
      const Ta = cross(ra, d), Tb = cross(rb, d), Ia = iI(a, Ta), Ib = iI(b, Tb);
      const bias = i ? 0 : s > 0 ? -s / h : 8.7 * Math.max(-s - 0.001, 0);
      const w = a.im + b.im + dot(Ta, Ia) + dot(Tb, Ib);
      return { d, Ta, Tb, Ia, Ib, bias, w, j: prev?.rows[i].j ?? 0 };
    });
    const c = { a, b, p, rows, mu: (a.friction + b.friction) / 2, e: (a.restitution + b.restitution) / 2 };
    return Object.assign(c, { v0: rel(c, rows[0]) });
  };
  return {
    bodies,
    step(dt) {
      const all = [...bodies, ...statics], next = {}, C = [];
      const M = 0.02 + 2 * dt * Math.max(0, ...bodies.map((b) => norm(b.velocity) + 1.3 * norm(b.angularVelocity)));
      h = dt;
      all.forEach((b) => {
        b.R = T.map((i) => rot(b.quaternion, T.map((j) => +(i == j))));
        b.ext = b.R.reduce((s, u, j) => add(s, u.map(Math.abs), b.e[j]), [b.r, b.r, b.r]);
      });
      bodies.forEach((b) => (b.velocity = add(b.velocity, gravity, h)));
      all.forEach((a, i) => all.slice(i + 1).forEach((b) => {
        const k = a.id + "|" + b.id;
        if (!(a.im + b.im) || !a.ext.every((x, j) => Math.abs(a.position[j] - b.position[j]) < x + b.ext[j] + M)) return;
        const cs = manifold(a, b, M).map((m) => contact(a, b, m, cache[k] ?? []));
        if (cs.length) (next[k] = cs), C.push(...cs);
      }));
      cache = next;
      C.forEach((c) => c.rows.forEach((r) => push(c, r, r.j)));
      for (let it = 0; it < 6; it++) C.forEach((c) => T.forEach((i) => solve(c, i)));
      C.forEach((c) => c.v0 < -1 && c.rows[0].j > 0 && (c.rows[0].bias = -c.e * c.v0));
      for (let it = 0; it < 4; it++) C.forEach((c) => T.forEach((i) => solve(c, i)));
      bodies.forEach((b) => {
        const w = b.angularVelocity, q = b.quaternion;
        const r = [...add(q, add(cross(w, q), w, q[3]), h / 2), q[3] - (h / 2) * dot(w, q)];
        b.position = add(b.position, b.velocity, h);
        b.quaternion = r.map((x) => x / norm(r));
      });
    },
    addBody: (d) => (bodies.push(prep(d)), d),
    removeBody: (id) => bodies.splice(bodies.findIndex((b) => b.id === id) >>> 0, 1),
  };
}

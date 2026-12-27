const { abs, max, min, sign, sqrt } = Math;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const mad = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const det = (a, b, i, j) => a[i] * b[j] - a[j] * b[i];
const cross = (a, b) => [det(a, b, 1, 2), det(a, b, 2, 0), det(a, b, 0, 1)];
const axpy = (t, v, s) => ((t[0] += v[0] * s), (t[1] += v[1] * s), (t[2] += v[2] * s));
const unit = (v, l = sqrt(dot(v, v) + (v[3] || 0) ** 2)) => v.map((x) => x / l);
const rot = (q, v) => mad(v, cross(q, mad(cross(q, v), v, q[3])), 2);
const spin = (q, w, h) => unit([...mad(q, mad(cross(w, q), w, q[3]), h), q[3] - h * dot(w, q)]);
const mix = (b, f, o = b.position) => b.R.reduce((s, u, i) => mad(s, u, f(u, i)), o);
const ext = (b, n) => b.R.reduce((s, u, i) => s + abs(dot(u, n)) * b.h[i], 0);
const vel = (b, d, x) => dot(d, b.velocity) + dot(x, b.angularVelocity);

export function createSimulation(config) {
  let rows, old, now, dt;
  const make = (d) => {
    const { halfExtents: h = [0, 0, 0], radius: r = 0, mass = Infinity } = d;
    const I = h.map((x) => 1 / mass / ((dot(h, h) - x * x) / 3 + 0.4 * r * r));
    const b = { ...JSON.parse(JSON.stringify(d)), h, r, I, w: 1 / mass };
    for (const f of ["quaternion", "velocity", "angularVelocity"]) b[f] ||= [0, 0, 0, 1];
    return b;
  };
  const bodies = config.bodies.map(make);
  const contact = (a, b, n, p, f) => {
    const c = ext(a, n) + a.r + dot(mad(a.position, p, -1), n);
    const t = unit(cross(n, abs(n[0]) < 0.6 ? [1, 0, 0] : [0, 1, 0]));
    if (!(c > -0.004)) return;
    const j = now.set((f += a.k * 9e5 + b.k * 99), old.get(f) || [0, 0, 0]).get(f);
    [n, t, cross(n, t)].forEach((d, i) => {
      const X = [a, b].map((o) => cross(mad(p, o.position, -1), d));
      const Y = [a, b].map((o, g) => mix(o, (u, k) => o.I[k] * dot(u, X[g]), [0, 0, 0]));
      const k = a.w + b.w + dot(X[0], Y[0]) + dot(X[1], Y[1]);
      const speed = () => vel(b, d, X[1]) - vel(a, d, X[0]);
      const rest = -b.restitution * (speed() + 1);
      const bias = i ? 0 : max(min(c, max(0, c / 5 - 0.001)) / dt, rest);
      rows.push((it) => {
        const m = i ? sqrt(a.friction * b.friction) * j[0] : Infinity;
        const s = max(i && -m, min(m, j[i] + (it && (bias - speed()) / k)));
        const ds = s - (it && j[i]);
        axpy(a.velocity, d, -ds * a.w);
        axpy(a.angularVelocity, Y[0], -ds);
        axpy(b.velocity, d, ds * b.w);
        axpy(b.angularVelocity, Y[1], ds);
        return abs(j[i] - (j[i] = s));
      });
    });
  };
  const clip = (x, y, n, all) => {
    const L = x.V.map((v) => y.R.map((u, k) => dot(mad(v, y.position, -1), u) / (y.h[k] + 0.005)));
    for (let e = 0; e < 12; e++) {
      const v = ((e & 3) << ((e >> 2) + 1)) % 7;
      const w = v | (1 << (e >> 2));
      const hit = (g) => L[v].map((o, k, _, s = L[w][k] - o || 1e-9) => (g * sign(s) - o) / s);
      const T = [max(0, ...hit(-1)), min(1, ...hit(1))];
      for (const [s, t] of T.entries())
        if (T[0] <= T[1] && (t % 1 ? all : e < 4))
          contact(y, x, n, mad(mad(x.V[v], x.V[v], -t), x.V[w], t), e * 2 + s);
    }
  };
  const collide = (a, b) => {
    const d = mad(b.position, a.position, -1);
    let n = [0, 0, 0, -Infinity];
    if (b.r) {
      const q = mix(a, (u, i) => max(-a.h[i], min(a.h[i], dot(d, u))));
      n = unit(mad(b.position, q, -1));
      return contact(a, b, n, mad(b.position, n, -b.r), 0);
    }
    for (let i = 0; i < 15; i++) {
      const u = unit(a.R[i] || b.R[i - 3] || cross(a.R[i % 3], b.R[(i / 3 - 2) | 0]));
      const o = dot(d, u);
      const s = abs(o) - ext(a, u) - ext(b, u);
      if (s > 0.005) return;
      if (s > n[3] + 1e-3) n = [...u.map((c) => (o < 0 ? -c : c)), s];
    }
    clip(b, a, n, 1);
    clip(a, b, n.map((c) => -c));
  };
  return {
    bodies,
    step(h) {
      [rows, old, now, dt] = [[], now || new Map(), new Map(), h];
      [...config.staticBoxes.map(make), ...bodies].forEach((b, i, all) => {
        b.position = mad(b.position, b.velocity, dt);
        b.quaternion = spin(b.quaternion, b.angularVelocity, dt / 2);
        axpy(b.velocity, config.gravity, b.w && dt);
        b.R = [0, 1, 2].map((i) => rot(b.quaternion, [+!i, i % 2, i >> 1]));
        b.V = [0, 1, 2, 3, 4, 5, 6, 7].map((v) => mix(b, (_, k) => ((v >> k) % 2 || -1) * b.h[k]));
        for (const a of all.slice(0, (b.k = i))) b.w && collide(a, b);
      });
      for (let it = 0, err = 1; it < 30 && err > 1e-6; it++)
        err = rows.reduce((m, row) => max(m, row(it)), +!it);
    },
    addBody: (d) => bodies[bodies.push(make(d)) - 1],
    removeBody: (id) => bodies.splice(bodies.findIndex((b) => b.id === id) >>> 0, 1),
  };
}

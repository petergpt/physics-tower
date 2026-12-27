export function createSimulation({gravity: G, bodies: src, staticBoxes}) {
  const V = (a, b, s = 1) => [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const X = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const mv = (m, v) => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
    m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
  const mtv = (m, v) => [m[0] * v[0] + m[3] * v[1] + m[6] * v[2], m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
    m[2] * v[0] + m[5] * v[1] + m[8] * v[2]];
  const qm = (a, b) => [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
  const setM = b => {
    const [x, y, z, w] = b.quaternion;
    b.m = [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
      2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
      2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)];
  };
  const rot = (b, w, s) => {
    const d = qm([...w, 0], b.quaternion), q = b.quaternion.map((x, i) => x + s / 2 * d[i]), n = Math.hypot(...q);
    b.quaternion = q.map(x => x / n);
    setM(b);
  };
  const I = (b, v) => mv(b.m, mtv(b.m, v).map((x, i) => x * b.ii[i]));
  const vel = (b, r) => V(b.velocity, X(b.angularVelocity, r));
  const wgt = (b, r, n) => {
    const x = X(r, n);
    return b.im + dot(x, I(b, x));
  };
  const add = (d, st) => {
    const s = d.shape == 'sphere', h = s ? [0, 0, 0] : d.halfExtents, m = st ? 0 : d.mass;
    const R = s ? d.radius : 0, pts = [];
    if (!st) for (const x of s ? [0] : [-1, -.675, 0, .675, 1]) for (const y of s ? [0] : [-1, 1])
      for (const z of s ? [0] : [-1, 0, 1]) pts.push([x * h[0], y * h[1], z * h[2]]);
    const b = {
      ...d, h, R, pts, im: m && 1 / m, br: st ? 1e9 : Math.hypot(...h) + R,
      position: [...d.position], quaternion: [...(d.quaternion || [0, 0, 0, 1])],
      velocity: [...(d.velocity || [0, 0, 0])], angularVelocity: [...(d.angularVelocity || [0, 0, 0])],
      ii: !m ? [0, 0, 0] : s ? [0, 0, 0].fill(2.5 / (m * R * R))
        : [1, 2, 0].map((_, i) => 3 / (m * (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2)))
    };
    b.ii = !m ? b.ii : s ? b.ii : [0, 1, 2].map(i => 3 / (m * (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2)));
    setM(b);
    return b;
  };
  const bodies = src.map(d => add(d)), sts = staticBoxes.map(d => add(d, 1));
  const mov = (b, n, r, s) => {
    if (!b.im) return;
    b.position = V(b.position, n, s * b.im);
    rot(b, I(b, X(r, n)), s);
  };
  const imp = (b, r, P, s) => {
    b.velocity = V(b.velocity, P, s * b.im);
    b.angularVelocity = V(b.angularVelocity, I(b, X(r, P)), s);
  };
  const ev = ({a, b, p, r}) => {
    const w = V(b.position, mv(b.m, p)), q = mtv(a.m, V(w, a.position, -1));
    for (let i = 0; i < 3; i++) if (Math.abs(q[i]) > a.h[i] + a.R + r) return [-1];
    let l = V(q, q.map((x, i) => Math.max(-a.h[i], Math.min(a.h[i], x))), -1), d = Math.hypot(...l), D;
    if (d > 1e-9) {
      l = l.map(x => x / d);
      D = a.R + r - d;
    } else {
      let j = 0, e = 9;
      q.forEach((x, i) => a.h[i] - Math.abs(x) < e && (e = a.h[i] - Math.abs(x), j = i));
      l = [0, 0, 0];
      l[j] = q[j] < 0 ? -1 : 1;
      D = a.R + r + e;
    }
    const n = mv(a.m, l);
    return [D, n, V(w, n, -r)];
  };
  const fix = (c, first) => {
    const [D, n, cp] = ev(c), {a, b} = c;
    if (D <= 0) return;
    const ra = V(cp, a.position, -1), rb = V(cp, b.position, -1), l = D / (wgt(a, ra, n) + wgt(b, rb, n));
    c.l += l;
    c.n = n;
    if (first) c.vn = dot(n, V(vel(b, rb), vel(a, ra), -1));
    mov(a, n, ra, -l);
    mov(b, n, rb, l);
  };
  return {
    bodies,
    addBody: d => (bodies.push(add(d)), bodies.at(-1)),
    removeBody: id => {
      const i = bodies.findIndex(b => b.id === id);
      if (i >= 0) bodies.splice(i, 1);
    },
    step(dt) {
      const N = 3, h = dt / N, all = [...bodies, ...sts];
      for (let s = 0; s < N; s++) {
        for (const b of bodies) {
          b.p0 = b.position;
          b.q0 = b.quaternion;
          b.velocity = V(b.velocity, G, h);
          b.position = V(b.position, b.velocity, h);
          rot(b, b.angularVelocity, h);
        }
        const cs = [];
        for (const a of all) for (const b of all) {
          if (a === b || !b.im) continue;
          if (Math.hypot(...V(a.position, b.position, -1)) > a.br + b.br + .05) continue;
          for (const p of b.pts) {
            const c = {a, b, p, r: b.R, l: 0};
            fix(c, 1);
            if (c.l) cs.push(c);
          }
        }
        for (let k = 0; k < 2; k++) for (const c of cs) fix(c);
        for (const b of bodies) {
          const dq = qm(b.quaternion, [-b.q0[0], -b.q0[1], -b.q0[2], b.q0[3]]);
          b.velocity = V(b.position, b.p0, -1).map(x => x / h);
          b.angularVelocity = dq.slice(0, 3).map(x => 2 * x / h * (dq[3] < 0 ? -1 : 1));
        }
        for (const c of cs) {
          const {a, b, n} = c, mu = (a.friction + b.friction) / 2, e = (a.restitution + b.restitution) / 2;
          const cp = V(V(b.position, mv(b.m, c.p)), n, -c.r), ra = V(cp, a.position, -1), rb = V(cp, b.position, -1);
          let vr = V(vel(b, rb), vel(a, ra), -1), vn = dot(vr, n);
          const vt = V(vr, n, -vn), vm = Math.hypot(...vt);
          if (vm > 1e-9) {
            const t = vt.map(x => x / vm), P = Math.min(vm / (wgt(a, ra, t) + wgt(b, rb, t)), mu * c.l / h);
            imp(a, ra, t, P);
            imp(b, rb, t, -P);
            vn = dot(V(vel(b, rb), vel(a, ra), -1), n);
          }
          const tg = c.vn < -1 ? -e * c.vn : 0;
          if (vn < tg) {
            const P = (tg - vn) / (wgt(a, ra, n) + wgt(b, rb, n));
            imp(a, ra, n, -P);
            imp(b, rb, n, P);
          }
        }
      }
    },
    dispose() {}
  };
}

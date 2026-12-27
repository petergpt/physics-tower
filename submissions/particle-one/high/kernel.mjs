const SB = 2, IT = 8, SP = .004, BT = .2, MR = 2, MG = .006, RV = 1, DP = .12, SW = 1.2, SL = .0144;
let uid = 0;
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2], ln = a => Math.sqrt(dot(a, a));
const ad = (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]], sb = (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
const sc = (a, s) => [a[0]*s, a[1]*s, a[2]*s], un = a => sc(a, 1 / (ln(a) || 1));
const cr = (a, b) => [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]];
const cb = (v, a, b) => v < a ? a : v > b ? b : v, qc = q => [-q[0], -q[1], -q[2], q[3]];
const nz = q => { const l = Math.sqrt(dot(q, q) + q[3]*q[3]) || 1; for (let i = 0; i < 4; i++) q[i] /= l; };
const qr = (q, v) => { const u = [q[0], q[1], q[2]], t = cr(u, v); return ad(v, sc(ad(sc(t, q[3]), cr(u, t)), 2)); };
const iI = (b, v) => { const l = qr(qc(b.q), v); return qr(b.q, [l[0]*b.ii[0], l[1]*b.ii[1], l[2]*b.ii[2]]); };
function mk(d) {
  const m = d.mass ?? 0;
  const b = {...d, mass: m, position: [...d.position], velocity: [...(d.velocity ?? [0, 0, 0])], im: 0, li: [0, 0, 0], t: 0,
    quaternion: [...(d.quaternion ?? [0, 0, 0, 1])], angularVelocity: [...(d.angularVelocity ?? [0, 0, 0])],
    friction: d.friction ?? .5, restitution: d.restitution ?? 0, sleep: false, uid: ++uid};
  b.p = b.position; b.q = b.quaternion; b.v = b.velocity; b.w = b.angularVelocity; b.ad = d.shape === 'sphere' ? .9 : .24;
  nz(b.q);
  if (d.shape === 'box') {
    const h = b.he = b.halfExtents = [...d.halfExtents];
    if (m > 0) b.li = [3/(m*(h[1]**2+h[2]**2)), 3/(m*(h[0]**2+h[2]**2)), 3/(m*(h[0]**2+h[1]**2))];
  } else {
    b.radius = d.radius;
    if (m > 0) b.li = [2.5/(m*b.radius**2), 2.5/(m*b.radius**2), 2.5/(m*b.radius**2)];
  }
  if (m > 0) b.im = 1 / m; else b.sleep = true;
  b.inv = b.im; b.ii = [...b.li];
  return b;
}
function clip(poly, n, d) {
  const out = [];
  for (let i = 0; i < poly.length; i++) {
    const p = poly[i], q = poly[(i + 1) % poly.length], dp = dot(p, n) - d, dq = dot(q, n) - d;
    if (dp <= 0) out.push(p);
    if (dp * dq < 0) out.push(ad(p, sc(sb(q, p), dp / (dp - dq))));
  }
  return out;
}
const rad = (ax, h, u) => h.reduce((s, x, i) => s + x * Math.abs(dot(ax[i], u)), 0);
function face(ref, inc, rn, ri, n, out) {
  const R = ref.ax, hr = ref.he;
  let j = 0, bd = 0, sg = -1;
  for (let k = 0; k < 3; k++) { const d = dot(inc.ax[k], rn); if (Math.abs(d) > bd) { bd = Math.abs(d); j = k; sg = d > 0 ? -1 : 1; } }
  const u = inc.ax[(j+1)%3], v = inc.ax[(j+2)%3], hu = inc.he[(j+1)%3], hv = inc.he[(j+2)%3], fc = ad(inc.p, sc(inc.ax[j], sg*inc.he[j]));
  let pl = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([a, b]) => ad(ad(fc, sc(u, a * hu)), sc(v, b * hv)));
  const plane = dot(ref.p, rn) + hr[ri];
  for (let k = 0; k < 3 && pl.length; k++) {
    if (k === ri) continue;
    const c = dot(ref.p, R[k]);
    pl = clip(clip(pl, R[k], c + hr[k]), sc(R[k], -1), hr[k] - c);
  }
  for (const p of pl) { const pen = plane - dot(p, rn); if (pen > -MG) out.push({p, n, pen}); }
}
function boxBox(a, b, out) {
  const A = a.ax, B = b.ax, ha = a.he, hb = b.he, dp = sb(b.p, a.p);
  let best = Infinity, ty = 0, i0 = 0, j0 = 0, n = [0, 1, 0];
  const test = (u, ra, rb, t, i, j) => {
    const d = ra + rb - Math.abs(dot(dp, u)) + (t > 2 ? 1e-3 : 0);
    if (d < best) { best = d; ty = t; i0 = i; j0 = j; n = sc(u, dot(dp, u) < 0 ? -1 : 1); }
  };
  for (let i = 0; i < 3; i++) { test(A[i], ha[i], rad(B, hb, A[i]), 1, i, 0); test(B[i], rad(A, ha, B[i]), hb[i], 2, 0, i); }
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    const c = cr(A[i], B[j]);
    if (ln(c) > 1e-5) { const u = un(c); test(u, rad(A, ha, u), rad(B, hb, u), 3, i, j); }
  }
  if (best < 0) return;
  if (ty < 3) { const f = ty === 2; return face(f ? b : a, f ? a : b, f ? sc(n, -1) : n, f ? j0 : i0, n, out); }
  const e = (o, ax, h, k, s) => ad(o.p, ad(sc(ax[(k+1)%3], s*h[(k+1)%3]*(dot(dp, ax[(k+1)%3]) < 0 ? 1 : -1)),
    sc(ax[(k+2)%3], s*h[(k+2)%3]*(dot(dp, ax[(k+2)%3]) < 0 ? 1 : -1))));
  const ea = e(a, A, ha, i0, -1), eb = e(b, B, hb, j0, 1), d1 = A[i0], d2 = B[j0];
  const r = sb(ea, eb), bt = dot(d1, d2), den = 1 - bt * bt;
  let t = cb(den > 1e-6 ? (dot(d2, r)*bt - dot(d1, r)) / den : 0, -ha[i0], ha[i0]);
  const s = cb(dot(d2, r) + t*bt, -hb[j0], hb[j0]);
  t = cb(s*bt - dot(d1, r), -ha[i0], ha[i0]);
  out.push({p: sc(ad(ad(ea, sc(d1, t)), ad(eb, sc(d2, s))), 0.5), n, pen: Math.min(best, 0.02)});
}
export function createSimulation(config) {
  const g = config.gravity ?? [0, -9.81, 0], statics = [], bodies = [], cs = [];
  let cache = new Map();
  for (const s of config.staticBoxes ?? []) statics.push(mk({...s, shape: 'box', mass: 0}));
  for (const d of config.bodies ?? []) bodies.push(mk(d));
  const ax = b => b.ax = [qr(b.q, [1, 0, 0]), qr(b.q, [0, 1, 0]), qr(b.q, [0, 0, 1])];
  const wake = b => { if (b.sleep && b.im) { b.sleep = false; b.t = 0; b.inv = b.im; b.ii = [...b.li]; } };
  const rel = c => sb(ad(c.b.v, cr(c.b.w, c.rb)), ad(c.a.v, cr(c.a.w, c.ra)));
  const k = (c, u) => c.a.inv + c.b.inv + dot(u, cr(iI(c.a, cr(c.ra, u)), c.ra)) + dot(u, cr(iI(c.b, cr(c.rb, u)), c.rb));
  const ap = (c, i) => {
    const ta = iI(c.a, cr(c.ra, i)), tb = iI(c.b, cr(c.rb, i));
    for (let j = 0; j < 3; j++) { c.a.v[j] -= i[j]*c.a.inv; c.b.v[j] += i[j]*c.b.inv; c.a.w[j] -= ta[j]; c.b.w[j] += tb[j]; }
  };
  function sphBox(bx, sp, sg) {
    const l = qr(qc(bx.q), sb(sp.p, bx.p)), h = bx.he;
    const c = [cb(l[0], -h[0], h[0]), cb(l[1], -h[1], h[1]), cb(l[2], -h[2], h[2])], dv = sb(l, c), dl = ln(dv);
    let nl, pen;
    if (dl > 1e-9) { if (dl >= sp.radius + MG) return; nl = sc(dv, 1 / dl); pen = sp.radius - dl; }
    else {
      let q = 0, bd = Infinity;
      for (let i = 0; i < 3; i++) { const t = h[i] - Math.abs(l[i]); if (t < bd) { bd = t; q = i; } }
      nl = [0, 0, 0]; nl[q] = l[q] > 0 ? 1 : -1; pen = sp.radius + bd;
    }
    cs.push({p: ad(bx.p, qr(bx.q, c)), n: sc(qr(bx.q, nl), sg), pen});
  }
  function sphSph(a, b) {
    const d = sb(b.p, a.p), dl = ln(d), rr = a.radius + b.radius;
    if (dl >= rr + MG) return;
    const n = dl > 1e-9 ? sc(d, 1 / dl) : [0, 1, 0];
    cs.push({p: ad(a.p, sc(n, a.radius - (rr - dl) * 0.5)), n, pen: rr - dl});
  }
  function pair(a, b) {
    if (a.sleep && b.sleep) return;
    const s = cs.length;
    if (a.shape === 'sphere') { if (b.shape === 'sphere') sphSph(a, b); else sphBox(b, a, -1); }
    else if (b.shape === 'sphere') sphBox(a, b, 1);
    else boxBox(a, b, cs);
    for (let i = s; i < cs.length; i++) { cs[i].a = a; cs[i].b = b; }
    if (cs.length > s && a.sleep !== b.sleep) {
      const m = a.sleep ? b : a;
      if (dot(m.v, m.v) + dot(m.w, m.w) > 0.04) wake(a.sleep ? a : b);
    }
  }
  function sub(h) {
    for (const b of bodies) {
      if (b.sleep) continue;
      const e = Math.exp(-(dot(b.v, b.v) + dot(b.w, b.w)) / 0.03), fl = 1 + (DP + SW*e)*h, fa = 1 + (b.ad + SW*e)*h;
      for (let j = 0; j < 3; j++) { b.v[j] = (b.v[j] + g[j]*h) / fl; b.w[j] /= fa; }
    }
    cs.length = 0;
    for (const b of bodies) if (b.shape === 'box') ax(b);
    for (const s of statics) ax(s);
    for (let i = 0; i < bodies.length; i++) for (let j = i + 1; j < bodies.length; j++) pair(bodies[i], bodies[j]);
    for (const s of statics) for (const b of bodies) pair(s, b);
    for (const c of cs) {
      c.ra = sb(c.p, c.a.p); c.rb = sb(c.p, c.b.p); c.jn = 0; c.kn = k(c, c.n);
      c.mu = Math.sqrt(c.a.friction * c.b.friction);
      const vn = dot(rel(c), c.n), e = Math.max(c.a.restitution, c.b.restitution);
      c.bias = Math.max(Math.min(BT * Math.max(0, c.pen - SP) / h, MR), e * Math.max(0, -vn - RV));
    }
    const next = new Map();
    for (const c of cs) {
      const id = c.a.uid * 1048576 + c.b.uid;
      let grp = next.get(id);
      if (!grp) next.set(id, grp = []);
      grp.push(c);
      for (const o of cache.get(id) ?? []) if (o.jn > c.jn && ln(sb(o.p, c.p)) < 0.05) c.jn = o.jn;
      if (c.jn > 0) ap(c, sc(c.n, c.jn));
    }
    cache = next;
    for (let it = 0; it < IT; it++) {
      for (const c of cs) {
        if (c.kn <= 0) continue;
        const nl = Math.max(c.jn + (c.bias - dot(rel(c), c.n)) / c.kn, 0), dj = nl - c.jn;
        c.jn = nl; ap(c, sc(c.n, dj));
      }
      for (const c of cs) {
        if (c.jn <= 0) continue;
        const rv = rel(c), vt = sb(rv, sc(c.n, dot(rv, c.n))), vl = ln(vt);
        if (vl > 1e-8) ap(c, sc(sc(vt, -1 / vl), Math.min(vl / k(c, sc(vt, -1 / vl)), c.mu * c.jn)));
      }
    }
    for (const b of bodies) {
      if (b.sleep) continue;
      const u = sc(b.w, h * 0.5), d = cr(u, b.q), w = -dot(u, b.q), q3 = b.q[3];
      for (let j = 0; j < 3; j++) { b.p[j] += b.v[j]*h; b.q[j] += d[j] + u[j]*q3; }
      b.q[3] += w; nz(b.q);
      b.t = dot(b.v, b.v) < SL && dot(b.w, b.w) < 4 * SL ? b.t + h : 0;
      if (b.t > 0.45) {
        b.sleep = true; b.inv = 0; b.ii = [0, 0, 0];
        for (let j = 0; j < 3; j++) { b.v[j] = 0; b.w[j] = 0; }
      }
    }
  }
  return {
    bodies,
    step(dt) { for (let i = 0; i < SB; i++) sub(dt / SB); },
    addBody(d) { const b = mk(d); bodies.push(b); return b; },
    removeBody(id) { const i = bodies.findIndex(b => b.id === id); if (i >= 0) bodies.splice(i, 1); },
    dispose() {},
  };
}

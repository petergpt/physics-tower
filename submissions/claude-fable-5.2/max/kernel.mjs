// Topple physics kernel: impulse-based rigid bodies, contacts from box cores.
// Every shape is a box core inflated by a radius: a sphere is a zero-size core
// with its own radius; a cuboid keeps its exact faces and half-extents, as a
// core shrunk by a 3.5 cm collision margin (which only rounds its edges, by
// the size of the visual bevel). Contacts sample the core vertices and edges
// of one body against the distance field of the other body's core.
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const det = (a, b, i, j) => a[i] * b[j] - a[j] * b[i];
const cross = (a, b) => [det(a, b, 1, 2), det(a, b, 2, 0), det(a, b, 0, 1)];
const add = (a, b, s) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const mul = (m, v) => [dot(m[0], v), dot(m[1], v), dot(m[2], v)];
// Rotate the world vector v into the frame of the unit quaternion q.
const rot = (q, v) => add(v, cross(q, add(cross(q, v), v, -q[3])), 2);
const toLocal = (b, p) => rot(b.quaternion, add(p, b.position, -1));
// Velocity of the material point of b at offset r from its centre.
const vel = (b, r) => add(cross(b.angularVelocity, r), b.velocity, 1);
// Inverse effective mass of b at offset r along the direction d (b.im is the
// inverse mass, b.W the inverse inertia tensor in world axes).
const nK = (b, r, d) => b.im + dot(cross(mul(b.W, cross(r, d)), r), d);
// Apply the impulse s * P to b at offset r; kick applies the impulse P of a
// contact to its bodies (+P to A, -P to B) and returns P.
const push = (b, r, P, s) => {
  b.velocity = add(b.velocity, P, s * b.im);
  b.angularVelocity = add(b.angularVelocity, mul(b.W, cross(r, P)), s);
};
const kick = (c, P) => (push(c.A, c.ra, P, 1), push(c.B, c.rb, P, -1), P);
// list: contacts of the latest step; list.odd flips the solver sweep direction.
export function createSimulation({ gravity, bodies, staticBoxes }, list = []) {
  const step = (h, all = [...staticBoxes, ...bodies], M = 0.02) => {
    for (const b of all) {
      // Core half-extents and rounding radius; rest pose for the static boxes.
      const s = b.halfExtents || Array(3).fill(b.radius);
      b.core = s.map((x) => x - (b.round = b.radius || 0.035));
      b.quaternion ||= [...(b.velocity ||= b.angularVelocity ||= [0, 0, 0]), 1];
      // Move with the velocity solved in the previous step, then add gravity
      // (the static boxes have no mass, hence zero inverse mass and inertia).
      b.position = add(b.position, b.velocity, h);
      const [q, w] = [b.quaternion, b.angularVelocity.map((x) => (x * h) / 2)];
      const p = [...add(add(q, cross(w, q), 1), w, q[3]), q[3] - dot(w, q)];
      b.quaternion = p.map((x) => x / Math.hypot(...p));
      b.velocity = add(b.velocity, gravity, (b.im = 1 / b.mass || 0) && h);
      // M: speculative contact margin, set by the fastest body (capped).
      M = Math.min(0.27, Math.max(M, 0.02 + h * Math.hypot(...b.velocity)));
      // Rotation matrix rows (the world axes in the body frame), core corners
      // about the centre (bit k of i picks the side along axis k), inverse
      // inertia (solid sphere or cuboid) and bounds as [-min, max] per axis.
      b.R = [0, 1, 2].map((i) => rot(b.quaternion, [+!i, i % 2, i >> 1]));
      const vert = (i) => b.core.map((x, k) => ((i >> k) & 1 ? x : -x));
      b.verts = [...Array(b.core[0] ? 8 : 1)].map((_, i) => mul(b.R, vert(i)));
      const d = s.map((x) => ((b.radius ? 5 : 3) * b.im) / (dot(s, s) - x * x));
      b.W = b.R.map((u) => b.R.map((v) => dot(u, v.map((x, k) => x * d[k]))));
      const e = b.R.map((u) => dot(u.map(Math.abs), b.core) + b.round);
      b.box = e.flatMap((x, k) => [x - b.position[k], x + b.position[k]]);
    }
    // Impulses of the previous step, keyed by contact feature, for warm starts.
    const old = new Map(list.splice(0).map((c) => [c.id, c.J]));
    // Contacts of every ordered pair: the core vertices (j = 0) and edges of A,
    // in the frame of B, clipped to the core of B grown by the reach of both.
    for (const [a, A] of all.entries())
      for (const [b, B] of all.entries()) {
        if (a == b || A.box.some((x, m) => x + B.box[m ^ 1] + M < 0)) continue;
        const H = B.core.map((x) => x + A.round + B.round + M);
        const V = A.verts.map((v) => toLocal(B, add(v, A.position, 1)));
        for (const [i, p] of V.entries())
          for (const j of [0, 1, 2, 4].filter((j) => !(i & j) && V[i | j])) {
            const d = add(V[i | j], p, -1);
            const f = (k, s) => ((d[k] < 0 ? -s : s) * H[k] - p[k]) / d[k];
            let lo = Math.max(0, f(0, -1), f(1, -1), f(2, -1));
            let [hi, q, m, g, len] = [Math.min(1, f(0, 1), f(1, 1), f(2, 1))];
            // Bisect towards the deepest point q of the clipped piece; a piece
            // lying flat on B (distance varying by < 3 cm) keeps its midpoint.
            // g is the offset of q from the core of B (m its depth inside).
            for (let k = 7, t; lo < hi && k--; ) {
              q = add(p, d, (t = (lo + hi) / 2));
              const e = q.map((x, k) => Math.abs(x) - B.core[k]);
              m = Math.min(0, Math.max(...e)) - 1e-9;
              g = e.map((x, k) => (q[k] < 0 ? -1 : 1) * Math.max(x - m, 0));
              const s = dot(g, d) / (len = Math.sqrt(dot(g, g)));
              [lo, hi] = [s < 0.03 ? t : lo, s > -0.03 ? t : hi];
            }
            // Surface separation, world normal (from B to A), contact arms.
            const sep = len + m - A.round - B.round;
            if (!(A.im + B.im && sep < (j ? M / 4 : M))) continue;
            const n = mul(B.R, g).map((x) => x / len);
            const rb = add(mul(B.R, q), n, -A.round - sep / 2);
            const ra = add(add(rb, B.position, 1), A.position, -1);
            const u = dot(add(vel(A, ra), vel(B, rb), -1), n);
            const up = -u * Math.max(A.restitution, B.restitution);
            // Effective mass along the normal (wn) and for the friction part
            // (wt, from the trace of the remaining tangential block).
            const K = (d) => nK(A, ra, d) + nK(B, rb, d);
            const wt = 1 / A.R.reduce((s, e) => s + K(e), -K(n));
            const id = ((a * 1e3 + b) * 8 + i) * 8 + j;
            // Normal velocity target: rebound for a touching impact, otherwise
            // close an open gap exactly (speculative contact) or push out
            // gently once the overlap exceeds a 5 mm slop.
            const fix = Math.max(sep, 0) + 0.2 * Math.min(sep + 0.005, 0);
            const aim = up > 0.5 && sep < 0.02 ? up : Math.min(0.5, -fix / h);
            const mu = (A.friction + B.friction) / 2;
            list.push({ id, A, B, n, ra, rb, wn: 1 / K(n), wt, aim, mu });
          }
      }
    // Warm start, then projected Gauss-Seidel sweeps on whole contact impulses:
    // candidate P, non-negative normal part k, friction part scaled into the
    // Coulomb cone; the change of the accumulated impulse J is applied.
    if ((list.odd = !list.odd)) list.reverse();
    for (const c of list) c.J = kick(c, old.get(c.id) || [0, 0, 0]);
    for (let i = 9e3 / (list.length + 225); i > 0; i--)
      for (const c of list) {
        const e = add(add(vel(c.A, c.ra), vel(c.B, c.rb), -1), c.n, -c.aim);
        const P = add(add(c.J, e, -c.wt), c.n, dot(e, c.n) * (c.wt - c.wn));
        const k = Math.max(0, dot(P, c.n));
        const f = Math.min(1, (c.mu * k) / (Math.sqrt(dot(P, P) - k * k) || 1));
        const J = add(add(P, P, f - 1), c.n, k * (1 - f));
        c.J = add(c.J, kick(c, add(J, c.J, -1)), 1);
      }
  };
  const cut = (i) => bodies.splice(bodies.findIndex((b) => b.id == i) >>> 0, 1);
  return { bodies, step, addBody: (d) => (bodies.push(d), d), removeBody: cut };
}

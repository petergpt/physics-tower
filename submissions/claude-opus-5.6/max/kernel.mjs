// Rigid-body physics for the tower. Every step is two half steps, and each half step moves the
// bodies, finds all contacts afresh and solves them, with friction, by sequential impulses.
//
// A body is its descriptor plus `X`, the three half-axes of its box in world space, and `I`, the
// inverse inertia about each of them for a mass of 1. A ball is a tiny box with a radius; the
// platform and the floor are boxes of infinite mass. O is the zero vector, kept a hair off zero so
// that hardly any two directions are ever exactly perpendicular, which would divide zero by zero.
// V and W are just the names of properties.
//
//   add(a, b, s)   a + b * s
//   rot(a, b)      cross product
//   lap(e, r, u)   overlap along u of two boxes that have the half-axes e and centres r apart
//   exit(e, c, x)  how many times x it takes from point c to leave the box with half-axes e
//   spin(b, t)     change in the angular velocity of b under the angular impulse t, for a mass of 1
const { abs, max, min, sign, sqrt, hypot, O = [1e-13, 2e-13, 3e-13] } = Math,
  [V, dot] = ['velocity', (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2]],
  add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s],
  rot = ([a, b, c], [x, y, z]) => [b * z - c * y, c * x - a * z, a * y - b * x],
  lap = (e, r, u) => e.reduce((s, v) => s + abs(dot(v, u)), -abs(dot(r, u))) / sqrt(dot(u, u)),
  exit = (e, c, x) => min(...e.map((u) => abs(dot(u, u) / dot(u, x)) - dot(u, c) / dot(u, x))),
  spin = (b, t) => b.X.reduce((w, u, i) => add(w, u, dot(u, t) * b.I[i]), O);

// The contacts at which an edge of box a, or the deepest point of ball a, is inside body b. Every
// pair is visited in both orders and has its own number K. Returns one solver function per contact.
// d leads from b to a, and g from the point of b closest to a's centre to that centre.
const hit = (a, b, K, B = b.X, d = add(a.position, b.position, -1), g, E) => {
  g = B.reduce((v, u) => add(v, u, -max(-1, min(1, dot(d, u) / dot(u, u)))), d);
  // Nothing to do for bodies that are apart, or for a body and itself (where lap is not a number).
  if (!(lap((E = [...B, ...a.X]), d, g) > -a.radius - b.radius)) return [];

  // Separating axis test. The candidates are g, the faces of both boxes and the cross products of
  // their edges; m is the one with the least overlap, n the unit normal along it towards a, and up
  // the speed at which a should rebound.
  const U = [...a.X, ...a.X.flatMap((u) => B.map((v) => rot(u, v)))],
    m = [...B, g, ...U].reduce((m, u) => (lap(E, d, u) < lap(E, d, m) ? u : m)),
    [n, W] = [add(O, m, sign(dot(d, m)) / hypot(...m)), 'angularVelocity'],
    up = -a.restitution * dot(add(a[V], b[V], -1), n) - 0.02;

  // Box a has twelve edges c + x * [-1, 1], as many as U has members. Each touches at r, the middle
  // of the part that is inside b. Every contact becomes a function that does one solver pass: u is
  // the depth of r along n, j the impulse on b so far, k the inverse effective mass along n, S both
  // bodies with lever arm and signed inverse mass, and m the impulses remembered from the last half
  // step (in the first pass only).
  return U.flatMap((_, i, __, [x, y, z] = [...a.X, ...a.X].slice(i % 3)) => {
    const [c, R = a.radius] = [add(add(d, z, i % 2 || -1), y, (i & 2) - 1)],
      [h, l] = [1, -1].map((t) => min(1, R ? 1 - i : exit(B, c, add(O, x, t))));
    return h + l > 0 ? [[add(add(c, x, (h - l) / 2), n, -R), i]] : [];
  }).map(([r, i], _, __, j = O, u = b.radius + exit(B, r, n) || 0, k = 0) =>
    (m, S = [b, a].map((o, i) => [o, add(r, d, -i), (i || -1) / o.mass])) => {
      for (let [o, r] of k ? [] : S) k += (1 + dot(rot(r, n), spin(o, rot(r, n)))) / o.mass;
      // The normal impulse N ends the approach and some of the overlap but never pulls. T would end
      // the sliding and is capped by the friction cone. J is the change of the impulse on a.
      const v = add(...S.map(([o, r]) => add(o[V], rot(o[W], r))), -1),
        N = max(1e-9, 0.93 * ((max(14 * u, up) + dot(v, n)) / k - dot(j, n))),
        [T, g] = [rot(n, rot(n, add(j, v, -0.25 / k))), m?.get(K + i)],
        J = g ?? add(add(j, n, N), T, min(1, (a.friction * N) / hypot(...T)));
      for (let [o, r, s] of S) (o[V] = add(o[V], J, s)), (o[W] = add(o[W], spin(o, rot(r, J)), s));
      // Resting impulses are remembered in full, those of a violent impact only in part.
      return [K + i, add(O, (j = add(j, J, -1)), -min(1, 1 / dot(j, j)))];
    });
};

// c is the config and `old` maps contacts to the impulses of the last half step. The static boxes
// borrow the resting pose of block 0 and feel no gravity (h = 0).
export const createSimulation = (c, old, B = c.bodies, F = c.staticBoxes) => ({
  bodies: F.map((b, i) => (F[i] = { ...B[0], ...b, mass: 1 / 0, h: 0 })) && B,
  addBody: (b) => B[B.push({ halfExtents: [1e-6, 1e-6, 1e-6], ...b }) - 1],
  removeBody: (id) => B.some((b, i) => b.id === id && B.splice(i, 1)),
  // t is a quarter of the step. Its default runs the first half step before the second one begins.
  // A holds all bodies, the static ones first, and H collects the contacts of all pairs.
  step(dt, t = this.step(dt, dt / 4) ?? dt / 4, A = [...F, ...B], H = []) {
    A.map((b, q, p, e = b.halfExtents, w = add(O, b.angularVelocity, t)) => {
      // Turn the old quaternion q by the small rotation w into the new one, p, of the same length.
      (q = b.quaternion.map((x) => x / hypot(1, ...w))), (b.radius ??= 0);
      p = b.quaternion = [...add(q, add(rot(w, q), w, q[3])), q[3] - dot(w, q)];
      (b.position = add(b.position, b[V], 2 * t)), (b[V] = add(b[V], c.gravity, b.h ?? 2 * t));
      b.X = e.map((x, i, _, v = O.with(i, x)) => add(v, rot(p, add(rot(p, v), v, p[3])), 2));
      b.I = e.map((x) => 3 / (dot(e, e) - x * x + 1.2 * b.radius ** 2) / x / x);
    }).map((_, p) => A.map((b, q) => H.push(...hit(A[p], b, q * 12 + p / 99))));
    old = new Map([old, ...Array(6)].reduce((_, m) => H.map((f) => f(m)), 0));
  },
});

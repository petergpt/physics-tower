const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const skin = 0.006;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const scale = (a, s) => a.map(x => x * s);
const offset = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const length = a => Math.sqrt(dot(a, a));
const unit = a => scale(a, 1 / length(a));
function accumulate(a, b, s) {
  for (let i = 0; i < 3; i++) a[i] += b[i] * s;
}

function prepare(body) {
  const { radius, halfExtents: h, mass } = body;
  const inverseMass = mass ? 1 / mass : 0;
  return {
    ...body,
    inverseMass,
    inertia: axes.map((_, i) => radius
      ? 2.5 * inverseMass / radius ** 2
      : 3 * inverseMass / (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2)),
    position: [...body.position],
    quaternion: [...(body.quaternion ?? [0, 0, 0, 1])],
    velocity: [...(body.velocity ?? [0, 0, 0])],
    angularVelocity: [...(body.angularVelocity ?? [0, 0, 0])],
    previous: new Map(),
  };
}

function updateBounds(body) {
  const q = body.quaternion.slice(0, 3);
  body.axes = axes.map(axis => {
    const t = scale(cross(q, axis), 2);
    return offset(offset(axis, t, body.quaternion[3]), cross(q, t));
  });
  body.bounds = axes.map((_, i) => body.radius ?? body.axes.reduce(
    (sum, axis, j) => sum + Math.abs(axis[i]) * body.halfExtents[j], 0,
  ));
}

function inertia(body, v) {
  const result = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    const axis = body.axes[i];
    accumulate(result, axis, dot(axis, v) * body.inertia[i]);
  }
  return result;
}

function clip(polygon, origin, axis, limit) {
  const result = [];
  for (let i = 0; i < polygon.length; i++) {
    const a = polygon[i], b = polygon[(i + 1) % polygon.length];
    const da = dot(offset(a, origin, -1), axis) - limit;
    const db = dot(offset(b, origin, -1), axis) - limit;
    if (da <= 0) result.push(a);
    if (da * db < 0) result.push(offset(a, offset(b, a, -1), da / (da - db)));
  }
  return result;
}

function faceContacts(a, b, i, n, emit) {
  const center = offset(a.position, n, a.halfExtents[i]);
  const alignment = b.axes.map(axis => Math.abs(dot(axis, n)));
  const j = alignment.indexOf(Math.max(...alignment));
  const incident = offset(b.position, b.axes[j], -Math.sign(dot(b.axes[j], n)) * b.halfExtents[j]);
  const u = scale(b.axes[(j + 1) % 3], b.halfExtents[(j + 1) % 3]);
  const v = scale(b.axes[(j + 2) % 3], b.halfExtents[(j + 2) % 3]);
  let polygon = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(
    ([s, t]) => offset(offset(incident, u, s), v, t),
  );
  for (const k of [(i + 1) % 3, (i + 2) % 3]) {
    for (const sign of [-1, 1]) {
      polygon = clip(polygon, center, scale(a.axes[k], sign), a.halfExtents[k]);
    }
  }
  for (const point of polygon) {
    const gap = dot(offset(point, center, -1), n);
    if (gap <= skin) emit(offset(point, n, -gap / 2), gap);
  }
}

function edgeCenter(body, i, normal) {
  const point = [...body.position];
  body.axes.forEach((axis, j) => {
    if (j !== i) accumulate(point, axis, Math.sign(dot(normal, axis)) * body.halfExtents[j]);
  });
  return point;
}

function edgeContact(a, b, i, j, n) {
  const p = edgeCenter(a, i, n), q = edgeCenter(b, j, scale(n, -1));
  const u = a.axes[i], v = b.axes[j], delta = offset(q, p, -1);
  const uv = dot(u, v), du = dot(delta, u), dv = dot(delta, v);
  const h = a.halfExtents[i], k = b.halfExtents[j];
  const s = clamp((du - uv * dv) / (1 - uv * uv), -h, h);
  const t = clamp(s * uv - dv, -k, k);
  return scale(offset(offset(q, v, t), offset(p, u, clamp(du + t * uv, -h, h))), 0.5);
}

function boxes(a, b, delta, emit) {
  let gap = -Infinity, normal, best = 0;
  const candidates = [...a.axes, ...b.axes];
  for (const u of a.axes) for (const v of b.axes) candidates.push(cross(u, v));
  for (let i = 0; i < candidates.length; i++) {
    let n = candidates[i];
    if (i >= 6) {
      const size = length(n);
      if (size < 0.001) continue;
      n = scale(n, 1 / size);
    }
    const d = dot(delta, n);
    let separation = Math.abs(d);
    for (let j = 0; j < 3; j++) {
      separation -= Math.abs(dot(n, a.axes[j])) * a.halfExtents[j]
        + Math.abs(dot(n, b.axes[j])) * b.halfExtents[j];
    }
    if (separation > skin) return;
    // Prefer a face manifold when it is nearly as shallow as an edge contact.
    if (separation <= gap + (i >= 6 && best < 6 ? 0.003 : 1e-8)) continue;
    gap = separation;
    normal = d < 0 ? scale(n, -1) : n;
    best = i;
  }
  const face = (p, g) => emit(p, g, normal);
  if (best < 3) faceContacts(a, b, best, normal, face);
  else if (best < 6) faceContacts(b, a, best - 3, scale(normal, -1), face);
  else emit(edgeContact(a, b, Math.floor((best - 6) / 3), best % 3, normal), gap, normal);
}

function boxSphere(box, ball, delta, emit) {
  const local = box.axes.map(axis => dot(delta, axis));
  const h = box.halfExtents;
  const fromFace = local.map((x, i) => Math.abs(x) - h[i]);
  const largest = Math.max(...fromFace);
  const closest = local.map((x, i) => clamp(x, -h[i], h[i]));
  const displacement = offset(local, closest, -1);
  let distance = length(displacement);
  if (distance > ball.radius + skin) return;
  if (largest <= 0) {
    const i = fromFace.indexOf(largest);
    displacement[i] = Math.sign(local[i]) || 1;
    distance = largest;
  }
  const n = [0, 0, 0];
  box.axes.forEach((axis, i) => accumulate(n, axis, displacement[i]));
  const normal = largest <= 0 ? n : scale(n, 1 / distance);
  const gap = distance - ball.radius;
  emit(offset(ball.position, normal, -ball.radius - gap / 2), gap, normal);
}

function collide(a, b, emit) {
  const delta = offset(b.position, a.position, -1);
  for (let i = 0; i < 3; i++) {
    if (Math.abs(delta[i]) > a.bounds[i] + b.bounds[i] + skin) return;
  }
  // The scene's boxes precede all appended projectiles.
  if (!b.radius) boxes(a, b, delta, emit);
  else if (!a.radius) boxSphere(a, b, delta, emit);
  else {
    const distance = length(delta), gap = distance - a.radius - b.radius;
    if (gap > skin) return;
    const n = distance ? scale(delta, 1 / distance) : axes[0];
    emit(offset(a.position, n, a.radius + gap / 2), gap, n);
  }
}

// Each constraint row maps velocities to contact speed and impulses back to motion.
function row(a, b, ra, rb, direction) {
  const ja = cross(ra, direction), jb = cross(rb, direction);
  const wa = inertia(a, ja), wb = inertia(b, jb);
  const inverse = 1 / (a.inverseMass + b.inverseMass + dot(ja, wa) + dot(jb, wb));
  return {
    speed: () => dot(b.velocity, direction) + dot(b.angularVelocity, jb)
      - dot(a.velocity, direction) - dot(a.angularVelocity, ja),
    apply(impulse) {
      accumulate(a.velocity, direction, -impulse * a.inverseMass);
      accumulate(a.angularVelocity, wa, -impulse);
      accumulate(b.velocity, direction, impulse * b.inverseMass);
      accumulate(b.angularVelocity, wb, impulse);
    },
    inverse,
  };
}

function contact(a, b, point, gap, n, dt, previous) {
  const ra = offset(point, a.position, -1), rb = offset(point, b.position, -1);
  const u = unit(cross(n, Math.abs(n[0]) < 0.7 ? axes[0] : axes[1])), v = cross(n, u);
  const normal = row(a, b, ra, rb, n), tangent = row(a, b, ra, rb, u);
  const bitangent = row(a, b, ra, rb, v);
  const speed = normal.speed(), friction = Math.sqrt(a.friction * b.friction);
  const bounce = speed < -1 && gap <= 0 ? -Math.sqrt(a.restitution * b.restitution) * speed : 0;
  const target = Math.max(bounce, clamp((-gap - 0.0015) * 0.19 / dt, 0, 3))
    - Math.max(0, gap) / dt;
  const cached = previous.find(c => dot(c.n, n) > 0.97 && length(offset(c.point, point, -1)) < 0.045);
  const state = { point, n, impulse: cached?.impulse ?? 0, friction: cached?.friction ?? [0, 0, 0] };
  let x = dot(state.friction, u), y = dot(state.friction, v);
  return {
    state,
    warm() {
      normal.apply(state.impulse);
      tangent.apply(x);
      bitangent.apply(y);
    },
    solve() {
      const impulse = Math.max(0, state.impulse + normal.inverse * (target - normal.speed()));
      normal.apply(impulse - state.impulse);
      state.impulse = impulse;
      const tx = x - tangent.speed() * tangent.inverse;
      const ty = y - bitangent.speed() * bitangent.inverse;
      const limit = friction * impulse;
      const factor = Math.min(1, limit / (Math.sqrt(tx * tx + ty * ty) || 1));
      tangent.apply(tx * factor - x);
      bitangent.apply(ty * factor - y);
      x = tx * factor;
      y = ty * factor;
    },
    save() {
      state.friction = offset(scale(u, x), v, y);
    },
  };
}

function move(body, dt) {
  accumulate(body.position, body.velocity, dt);
  const q = body.quaternion, w = body.angularVelocity, half = dt / 2;
  const xyz = offset(q.slice(0, 3), offset(scale(w, q[3]), cross(w, q)), half);
  const scalar = q[3] - dot(w, q) * half;
  body.quaternion = scale([...xyz, scalar], 1 / Math.hypot(...xyz, scalar));
}

export function createSimulation(config) {
  const bodies = config.bodies.map(prepare), statics = config.staticBoxes.map(prepare);
  statics.forEach(updateBounds);
  return {
    bodies,
    addBody(descriptor) {
      const body = prepare(descriptor);
      bodies.push(body);
      return body;
    },
    removeBody(id) {
      const index = bodies.findIndex(body => body.id === id);
      if (index < 0) return;
      const [body] = bodies.splice(index, 1);
      for (const other of bodies) other.previous.delete(body);
    },
    step(dt) {
      const speed = bodies.reduce((max, b) => Math.max(max, length(b.velocity)), 0);
      const count = clamp(Math.ceil(speed * dt / 0.1), 1, 4);
      const h = dt / count;
      for (let substep = 0; substep < count; substep++) {
        const all = [...statics, ...bodies], contacts = [];
        for (let i = statics.length; i < all.length; i++) {
          const b = all[i], next = new Map();
          updateBounds(b);
          accumulate(b.velocity, config.gravity, h);
          for (let j = 0; j < i; j++) {
            const a = all[j];
            collide(a, b, (point, gap, normal) => {
              const c = contact(a, b, point, gap, normal, h, b.previous.get(a) ?? []);
              contacts.push(c);
              if (!next.has(a)) next.set(a, []);
              next.get(a).push(c.state);
            });
          }
          b.previous = next;
        }
        for (const c of contacts) c.warm();
        for (let i = 0; i < 14; i++) for (const c of contacts) c.solve();
        for (const c of contacts) c.save();
        for (const b of bodies) move(b, h);
      }
    },
  };
}

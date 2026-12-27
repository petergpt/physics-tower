const axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const skin = 0.003;
const zero = () => [0, 0, 0];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = ([x, y, z], [u, v, w]) => [y * w - z * v, z * u - x * w, x * v - y * u];
const length = v => Math.sqrt(dot(v, v));
const scale = (v, k) => [v[0] * k, v[1] * k, v[2] * k];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b, k = 1) => [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
const clamp = (x, limit) => Math.max(-limit, Math.min(limit, x));

function basis([x, y, z, w]) {
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],
    [2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w)],
    [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)],
  ];
}

function rotate([a, b, c], [x, y, z]) {
  return add(add(scale(a, x), b, y), c, z);
}

function inverseInertia(body, v) {
  return rotate(body.axes, body.axes.map((axis, i) => dot(axis, v) * body.inverseMoments[i]));
}

function extent(body, n) {
  const [x, y, z] = body.axes;
  const [a, b, c] = body.halfExtents;
  return a * Math.abs(dot(x, n)) + b * Math.abs(dot(y, n)) + c * Math.abs(dot(z, n));
}

function clip(polygon, n, limit) {
  const points = [];
  if (!polygon.length) return points;
  let a = polygon.at(-1), da = dot(a, n) - limit;
  for (const b of polygon) {
    const db = dot(b, n) - limit;
    if (da * db < 0) points.push(add(a, sub(b, a), da / (da - db)));
    if (db <= 0) points.push(b);
    a = b;
    da = db;
  }
  return points;
}

function facePoints(a, b, i, n) {
  const alignment = b.axes.map(axis => dot(axis, n));
  const j = alignment.reduce((best, d, k) =>
    Math.abs(d) > Math.abs(alignment[best]) ? k : best, 0);
  const u = (j + 1) % 3, v = (j + 2) % 3;
  const center = add(b.position, b.axes[j], -Math.sign(alignment[j]) * b.halfExtents[j]);
  const x = scale(b.axes[u], b.halfExtents[u]), y = scale(b.axes[v], b.halfExtents[v]);
  let polygon = [add(add(center, x), y), add(sub(center, x), y),
    sub(sub(center, x), y), sub(add(center, x), y)];
  for (let k = 0; k < 3; k++) {
    if (k === i) continue;
    for (const sign of [-1, 1]) {
      const side = scale(a.axes[k], sign);
      polygon = clip(polygon, side, dot(a.position, side) + a.halfExtents[k]);
    }
  }
  const plane = dot(a.position, n) + a.halfExtents[i];
  return polygon.flatMap(p => {
    const gap = dot(p, n) - plane;
    return gap <= skin ? [[add(p, n, -gap / 2), gap]] : [];
  });
}

function edgeCenter(body, n, i) {
  return body.axes.reduce((p, axis, k) => k === i ? p :
    add(p, axis, dot(axis, n) >= 0 ? body.halfExtents[k] : -body.halfExtents[k]), body.position);
}

function edgePoint(a, b, i, j, n) {
  const p = edgeCenter(a, n, i), q = edgeCenter(b, scale(n, -1), j);
  const u = a.axes[i], v = b.axes[j], delta = sub(q, p);
  const c = dot(u, v), x = dot(delta, u), y = dot(delta, v);
  const s = clamp((x - c * y) / (1 - c * c), a.halfExtents[i]);
  const t = clamp(c * s - y, b.halfExtents[j]);
  return scale(add(add(p, u, clamp(x + c * t, a.halfExtents[i])), add(q, v, t)), 0.5);
}

function boxContact(a, b, delta) {
  // Prefer a face manifold when several separating axes give nearly the same depth.
  let gap = -Infinity, normal, reference, i, j;
  function test(n, box, u, v) {
    const offset = dot(delta, n);
    const d = Math.abs(offset) - extent(a, n) - extent(b, n);
    if (d > skin) return false;
    if (d > gap + (box ? 0.0005 : 0.002)) {
      gap = d;
      normal = offset < 0 ? scale(n, -1) : n;
      reference = box;
      i = u;
      j = v;
    }
    return true;
  }
  for (const box of [a, b]) {
    for (let k = 0; k < 3; k++) if (!test(box.axes[k], box, k)) return;
  }
  for (let u = 0; u < 3; u++) {
    for (let v = 0; v < 3; v++) {
      const n = cross(a.axes[u], b.axes[v]), size = length(n);
      if (size > 0.001 && !test(scale(n, 1 / size), null, u, v)) return;
    }
  }
  const points = reference === a ? facePoints(a, b, i, normal) :
    reference === b ? facePoints(b, a, i, scale(normal, -1)) :
    [[edgePoint(a, b, i, j, normal), gap]];
  if (points.length) return [normal, points];
}

function sphereContact(a, b, delta) {
  let n, gap;
  if (a.shape === "sphere") {
    const size = length(delta);
    n = size > 0 ? scale(delta, 1 / size) : axes[0];
    gap = size - a.radius - b.radius;
  } else {
    const local = a.axes.map(axis => dot(axis, delta));
    const closest = local.map((d, i) => clamp(d, a.halfExtents[i]));
    const offset = sub(delta, rotate(a.axes, closest)), size = length(offset);
    if (size > 1e-9) {
      n = scale(offset, 1 / size);
      gap = size - b.radius;
    } else {
      const depths = a.halfExtents.map((h, i) => h - Math.abs(local[i]));
      const i = depths.indexOf(Math.min(...depths));
      n = scale(a.axes[i], local[i] < 0 ? -1 : 1);
      gap = -depths[i] - b.radius;
    }
  }
  if (gap <= skin) return [n, [[add(b.position, n, -b.radius - gap / 2), gap]]];
}

function row(a, b, ra, rb, axis) {
  const u = cross(ra, axis), v = cross(rb, axis);
  const ia = inverseInertia(a, u), ib = inverseInertia(b, v);
  const mass = 1 / (a.inverseMass + b.inverseMass + dot(u, ia) + dot(v, ib));
  return { axis, u, v, ia, ib, mass, impulse: 0 };
}

function rate(a, b, { axis, u, v }) {
  return dot(b.velocity, axis) + dot(b.angularVelocity, v) -
    dot(a.velocity, axis) - dot(a.angularVelocity, u);
}

function apply(a, b, row, impulse) {
  const { axis, ia, ib } = row;
  const change = impulse - row.impulse;
  if (!change) return;
  row.impulse = impulse;
  const p = change * a.inverseMass, q = change * b.inverseMass;
  for (let i = 0; i < 3; i++) {
    a.velocity[i] -= p * axis[i];
    b.velocity[i] += q * axis[i];
    a.angularVelocity[i] -= change * ia[i];
    b.angularVelocity[i] += change * ib[i];
  }
}

function solveNormal(a, b, n, target) {
  apply(a, b, n, Math.max(0, n.impulse + (target - rate(a, b, n)) * n.mass));
}

function solve({ a, b, rows: [n, t, u], target, friction }) {
  solveNormal(a, b, n, target);
  if (!(n.impulse || t.impulse || u.impulse)) return;
  const x = t.impulse - rate(a, b, t) * t.mass, y = u.impulse - rate(a, b, u) * u.mass;
  const factor = Math.min(1, friction * n.impulse / (Math.sqrt(x * x + y * y) || 1));
  apply(a, b, t, x * factor);
  apply(a, b, u, y * factor);
}

function advance(body, h) {
  body.position = add(body.position, add(body.velocity, body.push.velocity), h);
  const [x, y, z, w] = body.quaternion;
  const [u, v, t] = scale(add(body.angularVelocity, body.push.angularVelocity), h / 2);
  const q = [x + u * w + v * z - t * y, y + v * w + t * x - u * z,
    z + t * w + u * y - v * x, w - u * x - v * y - t * z];
  const size = Math.hypot(...q);
  body.quaternion = q.map(x => x / size);
}

export function createSimulation(config) {
  let serial = 0, previous = new Map(), lastStep = 0;
  function prepare(descriptor, inverseMass) {
    const { halfExtents: h, radius: r } = descriptor;
    const inverseMoments = h ? h.map((_, i) =>
      3 * inverseMass / (h[(i + 1) % 3] ** 2 + h[(i + 2) % 3] ** 2)) :
      axes.map(() => 2.5 * inverseMass / (r * r));
    return { ...descriptor, inverseMass, inverseMoments, serial: serial++, reach: h ? length(h) : 0,
      position: [...descriptor.position], quaternion: [...(descriptor.quaternion ?? [0, 0, 0, 1])],
      velocity: [...(descriptor.velocity ?? zero())],
      angularVelocity: [...(descriptor.angularVelocity ?? zero())], idle: 0,
      push: { inverseMass, velocity: zero(), angularVelocity: zero() } };
  }
  const fixed = config.staticBoxes.map(box => prepare({ ...box, shape: "box" }, 0));
  const bodies = config.bodies.map(d => prepare(d, 1 / d.mass));

  function substep(h) {
    const all = [...fixed, ...bodies], contacts = [], corrections = [], cache = new Map();
    function root(b) {
      while (b !== all[b.parent]) b = all[b.parent];
      return b;
    }
    all.forEach((b, i) => {
      b.axes = b.shape === "box" ? basis(b.quaternion) : axes;
      b.bounds = axes.map(n => b.shape === "box" ? extent(b, n) : b.radius);
      b.parent = i;
      b.active = false;
      b.canSleep = false;
    });
    for (let j = fixed.length; j < all.length; j++) {
      for (let i = 0; i < j; i++) {
        let a = all[i], b = all[j];
        if (a.shape === "sphere" && b.shape === "box") [a, b] = [b, a];
        const delta = sub(b.position, a.position);
        if (delta.some((d, k) => Math.abs(d) > a.bounds[k] + b.bounds[k] + skin)) continue;
        const key = a.serial + ":" + b.serial, old = previous.get(key);
        const hit = b.sleeping && (a.sleeping || !a.inverseMass) ? old?.hit :
          b.shape === "sphere" ? sphereContact(a, b, delta) : boxContact(a, b, delta);
        if (!hit) continue;
        cache.set(key, { a, b, hit });
        if (a.inverseMass) root(a).parent = root(b).parent;
      }
    }
    for (const b of bodies) if (!b.sleeping) root(b).active = true;
    for (const b of bodies) {
      if (!root(b).active) continue;
      if (b.sleeping) b.idle = 0;
      b.sleeping = false;
      b.velocity = add(b.velocity, config.gravity, h);
      b.push.velocity = zero();
      b.push.angularVelocity = zero();
    }
    for (const [key, pair] of cache) {
      const { a, b, hit: [n, points] } = pair;
      if (!a.inverseMass) root(b).canSleep = true;
      if (b.sleeping) continue;
      const t = cross(n, Math.abs(n[0]) < 0.6 ? axes[0] : axes[1]);
      const tangent = scale(t, 1 / length(t));
      const directions = [n, tangent, cross(n, tangent)];
      const old = previous.get(key)?.contacts;
      const friction = Math.sqrt(a.friction * b.friction);
      pair.contacts = points.map(([point, gap]) => {
        const ra = sub(point, a.position), rb = sub(point, b.position);
        const rows = directions.map(axis => row(a, b, ra, rb, axis));
        const closing = rate(a, b, rows[0]);
        let target = Math.min(0, -gap / h);
        if (gap <= 0 && closing < -1) target = -closing * Math.max(a.restitution, b.restitution);
        // Push overlapping bodies apart without adding to their physical velocities.
        if (gap < -0.001) {
          const bias = Math.min(2, 0.25 * (-gap - 0.001) / h);
          corrections.push({ a: a.push, b: b.push, n: { ...rows[0] }, bias });
        }
        const warm = old?.find(c => !c.used && dot(c.rows[0].axis, n) > 0.95 &&
          length(sub(point, c.point)) < 0.045);
        const impulse = warm?.rows.reduce((v, r) => add(v, r.axis, r.impulse), zero());
        if (warm) warm.used = true;
        const contact = { a, b, rows, target, friction, point, impulse };
        contacts.push(contact);
        return contact;
      });
    }
    for (const { a, b, rows, impulse } of contacts) {
      if (!impulse) continue;
      for (const r of rows) {
        const value = dot(impulse, r.axis) * (h / lastStep);
        apply(a, b, r, r === rows[0] ? Math.max(0, value) : value);
      }
    }
    for (let i = 0; i < 10; i++) for (const contact of contacts) solve(contact);
    for (let i = 0; i < 5; i++) {
      for (const { a, b, n, bias } of corrections) solveNormal(a, b, n, bias);
    }
    for (const { a, b, rows: [n] } of contacts) {
      if (a.inverseMass || b.shape !== "sphere" || !n.impulse) continue;
      const spin = length(b.angularVelocity);
      const resistance = 0.055 * n.impulse * b.radius * b.inverseMoments[0];
      b.angularVelocity = scale(b.angularVelocity, Math.max(0, 1 - resistance / (spin || 1)));
    }
    previous = cache;
    lastStep = h;
    for (const b of bodies) {
      if (b.sleeping) continue;
      const quiet = Math.max(length(b.velocity), length(b.push.velocity)) < 0.04 &&
        Math.max(length(b.angularVelocity), length(b.push.angularVelocity)) < 0.08;
      b.idle = quiet ? b.idle + h : 0;
      if (b.idle < 0.65) root(b).canSleep = false;
    }
    for (const b of bodies) {
      if (b.sleeping) continue;
      const group = root(b);
      b.island = group.serial;
      if (group.canSleep) {
        b.sleeping = true;
        b.velocity = zero();
        b.angularVelocity = zero();
      } else advance(b, h);
    }
  }

  return {
    bodies,
    step(dt) {
      let speed = -1;
      for (const b of bodies) {
        if (!b.sleeping) speed = Math.max(speed,
          length(b.velocity) + b.reach * length(b.angularVelocity));
      }
      if (speed < 0) return;
      const count = Math.min(16, Math.max(1, Math.ceil(dt * speed / 0.11)));
      for (let i = 0; i < count; i++) substep(dt / count);
    },
    addBody(descriptor) {
      const body = prepare(descriptor, 1 / descriptor.mass);
      bodies.push(body);
      return body;
    },
    removeBody(id) {
      const index = bodies.findIndex(b => b.id === id);
      if (index < 0) return;
      const [removed] = bodies.splice(index, 1);
      for (const b of bodies) {
        if (b.island !== removed.island) continue;
        b.sleeping = false;
        b.idle = 0;
      }
    },
  };
}

const zero = () => [0, 0, 0];
const add = (a, b, s = 1) => [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
const sub = (a, b) => add(a, b, -1);
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const clamp = (x, limit) => Math.max(-limit, Math.min(limit, x));
const basis = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const skin = 0.004;

function overlaps(a, b, delta, travel = basis[0], dt = 0) {
  return delta.every((d, i) =>
    Math.abs(d) <= a.bounds[i] + b.bounds[i] + skin + dt * Math.abs(travel[i]));
}

function accumulate(a, b, s) {
  a[0] += b[0] * s;
  a[1] += b[1] * s;
  a[2] += b[2] * s;
}

function pose(body) {
  if (body.shape === 'sphere') return;
  const q = body.quaternion;
  body.axes = basis.map(axis => {
    const turn = scale(cross(q, axis), 2);
    return add(add(axis, turn, q[3]), cross(q, turn));
  });
  body.bounds = basis.map(axis => extent(body, axis));
}

function extent(box, axis) {
  const [x, y, z] = box.axes;
  const [hx, hy, hz] = box.halfExtents;
  return hx * Math.abs(dot(x, axis)) + hy * Math.abs(dot(y, axis)) + hz * Math.abs(dot(z, axis));
}

function support(box, direction, omit = -1) {
  const point = [...box.position];
  for (let i = 0; i < 3; i++) {
    if (i === omit) continue;
    const sign = dot(box.axes[i], direction) < 0 ? -1 : 1;
    accumulate(point, box.axes[i], sign * box.halfExtents[i]);
  }
  return point;
}

function clip(points, axis, limit) {
  const kept = [];
  let a = points.at(-1);
  let da = a && dot(a, axis) - limit;
  for (const b of points) {
    const db = dot(b, axis) - limit;
    if ((da > 0) !== (db > 0)) kept.push(add(a, sub(b, a), da / (da - db)));
    if (db <= 0) kept.push(b);
    a = b;
    da = db;
  }
  return kept;
}

function faceContacts(face, other, normal, index) {
  const alignment = other.axes.map(axis => dot(axis, normal));
  const best = Math.max(...alignment.map(Math.abs));
  const i = alignment.findIndex(value => Math.abs(value) === best);
  const j = (i + 1) % 3;
  const k = (i + 2) % 3;
  const center = add(sub(other.position, face.position), other.axes[i],
    -Math.sign(alignment[i]) * other.halfExtents[i]);
  const u = scale(other.axes[j], other.halfExtents[j]);
  const v = scale(other.axes[k], other.halfExtents[k]);
  let polygon = [add(add(center, u), v), sub(add(center, u), v),
    sub(sub(center, u), v), add(sub(center, u), v)];
  for (let axis = 0; axis < 3; axis++) {
    if (axis === index) continue;
    polygon = clip(polygon, face.axes[axis], face.halfExtents[axis]);
    polygon = clip(polygon, scale(face.axes[axis], -1), face.halfExtents[axis]);
  }
  const contacts = [];
  for (const point of polygon) {
    const gap = dot(point, normal) - face.halfExtents[index];
    if (gap <= skin) contacts.push([add(add(face.position, point), normal, -gap / 2), gap]);
  }
  return contacts;
}

function edgeContact(a, b, normal, i, j) {
  const p = support(a, normal, i);
  const q = support(b, scale(normal, -1), j);
  const u = a.axes[i];
  const v = b.axes[j];
  const offset = sub(q, p);
  const uv = dot(u, v);
  const du = dot(offset, u);
  const dv = dot(offset, v);
  const s = clamp((du - uv * dv) / (1 - uv * uv), a.halfExtents[i]);
  const t = clamp(s * uv - dv, b.halfExtents[j]);
  return scale(add(add(p, u, clamp(du + t * uv, a.halfExtents[i])), add(q, v, t)), 0.5);
}

function boxes(a, b, delta) {
  let normal, first, second;
  let gap = -Infinity;
  function test(axis, i, j) {
    const distance = dot(delta, axis);
    const separation = Math.abs(distance) - extent(a, axis) - extent(b, axis);
    if (separation > skin) return false;
    // Keep a face manifold when an edge axis is only marginally better.
    if (separation > gap + (i >= 0 && j >= 0 ? 0.001 : 0)) {
      gap = separation;
      normal = scale(axis, distance < 0 ? -1 : 1);
      first = i;
      second = j;
    }
    return true;
  }
  for (let i = 0; i < 3; i++) {
    if (!test(a.axes[i], i, -1) || !test(b.axes[i], -1, i)) return;
  }
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const axis = cross(a.axes[i], b.axes[j]);
      const length = Math.sqrt(dot(axis, axis));
      if (length > 0.0001 && !test(scale(axis, 1 / length), i, j)) return;
    }
  }
  if (second < 0) return [normal, faceContacts(a, b, normal, first)];
  if (first < 0) return [normal, faceContacts(b, a, scale(normal, -1), second)];
  return [normal, [[edgeContact(a, b, normal, first, second), gap]]];
}

function sphereContact(a, b, delta) {
  const offset = [...delta];
  let inside = false;
  let distance = Infinity;
  let normal;
  if (a.shape === 'box') {
    for (let i = 0; i < 3; i++) {
      const axis = a.axes[i];
      const extent = a.halfExtents[i];
      const coordinate = dot(delta, axis);
      accumulate(offset, axis, -clamp(coordinate, extent));
      const clearance = extent - Math.abs(coordinate);
      if (clearance < distance) {
        distance = clearance;
        normal = scale(axis, coordinate < 0 ? -1 : 1);
      }
    }
    inside = distance >= 0;
  }
  const length = inside ? -distance : Math.sqrt(dot(offset, offset));
  const gap = length - b.radius - (a.radius ?? 0);
  if (gap > skin) return;
  if (!inside) normal = length > 0 ? scale(offset, 1 / length) : basis[0];
  return [normal, [[add(b.position, normal, -b.radius - gap / 2), gap]]];
}

function inertia(body, torque) {
  if (body.shape === 'sphere') return scale(torque, body.inertia[0]);
  const result = zero();
  for (let i = 0; i < 3; i++) {
    accumulate(result, body.axes[i], dot(torque, body.axes[i]) * body.inertia[i]);
  }
  return result;
}

function row(a, b, ra, rb, axis) {
  const u = cross(ra, axis);
  const v = cross(rb, axis);
  const ia = inertia(a, u);
  const ib = inertia(b, v);
  const mass = 1 / (a.inverseMass + b.inverseMass + dot(u, ia) + dot(v, ib));
  return { axis, u, v, ia, ib, mass, impulse: 0 };
}

function speed(a, b, r) {
  return dot(r.axis, b.velocity) - dot(r.axis, a.velocity)
    + dot(r.v, b.angularVelocity) - dot(r.u, a.angularVelocity);
}

function apply(a, b, r, change) {
  if (change === 0) return 0;
  if (a.inverseMass) {
    accumulate(a.velocity, r.axis, -change * a.inverseMass);
    accumulate(a.angularVelocity, r.ia, -change);
  }
  accumulate(b.velocity, r.axis, change * b.inverseMass);
  accumulate(b.angularVelocity, r.ib, change);
  return Math.abs(change);
}

function setImpulse(a, b, r, impulse) {
  const change = apply(a, b, r, impulse - r.impulse);
  r.impulse = impulse;
  return change;
}

function makeContact(a, b, normal, point, gap, dt, previous, friction, bounce) {
  const ra = sub(point, a.position);
  const rb = sub(point, b.position);
  const side = cross(normal, basis[Math.abs(normal[0]) < 0.7 ? 0 : 1]);
  const tangent = scale(side, 1 / Math.sqrt(dot(side, side)));
  const n = row(a, b, ra, rb, normal);
  const u = row(a, b, ra, rb, tangent);
  const v = row(a, b, ra, rb, cross(normal, tangent));
  const closing = speed(a, b, n);
  let target = -Math.max(0, gap) / dt;
  const bias = -0.2 * Math.min(0, gap + 0.001) / dt;
  if (closing < -1.3 && gap <= 0.001) target = Math.max(target, -bounce * closing);
  if (previous) {
    let nearest = 0.0064;
    let match = -1;
    for (let i = 0; i < previous.length; i++) {
      const offset = sub(point, previous[i].point);
      const distance = dot(offset, offset);
      if (distance < nearest && dot(normal, previous[i].n.axis) > 0.9) {
        nearest = distance;
        match = i;
      }
    }
    if (match >= 0) {
      const [old] = previous.splice(match, 1);
      const impulse = add(add(scale(old.n.axis, old.n.impulse), old.u.axis, old.u.impulse),
        old.v.axis, old.v.impulse);
      n.impulse = Math.max(0, dot(impulse, n.axis));
      u.impulse = dot(impulse, u.axis);
      v.impulse = dot(impulse, v.axis);
    }
  }
  return { a, b, point, n, u, v, target, friction, bias, push: 0 };
}

function solve(contact) {
  const { a, b, n, u, v, target, friction, bias, push } = contact;
  const change = (target - speed(a, b, n)) * n.mass;
  const normal = setImpulse(a, b, n, Math.max(0, n.impulse + change));
  const x = u.impulse - speed(a, b, u) * u.mass;
  const y = v.impulse - speed(a, b, v) * v.mass;
  const length = Math.sqrt(x * x + y * y);
  const cap = friction * n.impulse;
  const ratio = length > cap ? cap / length : 1;
  let correction = 0;
  // Use a separate velocity to correct overlap when updating poses.
  if (bias > 0 || push > 0) {
    const pa = a.correction;
    const pb = b.correction;
    const delta = Math.max(-push, (bias - speed(pa, pb, n)) * n.mass);
    correction = apply(pa, pb, n, delta);
    contact.push += delta;
  }
  return Math.max(normal, correction,
    setImpulse(a, b, u, x * ratio), setImpulse(a, b, v, y * ratio));
}

function integrate(body, dt) {
  const push = body.correction;
  accumulate(body.position, add(body.velocity, push.velocity), dt);
  const q = body.quaternion;
  const w = add(body.angularVelocity, push.angularVelocity);
  const xyz = add(q, add(cross(w, q), w, q[3]), dt / 2);
  const scalar = q[3] - dot(w, q) * dt / 2;
  const length = Math.sqrt(dot(xyz, xyz) + scalar * scalar);
  body.quaternion = [...scale(xyz, 1 / length), scalar / length];
  push.velocity.fill(0);
  push.angularVelocity.fill(0);
}

export function createSimulation(config) {
  let serial = 0;
  let cache = new Map();
  function bodyFrom(descriptor) {
    const inverseMass = descriptor.mass ? 1 / descriptor.mass : 0;
    const extents = descriptor.halfExtents;
    const inertia = extents ? extents.map((_, i) => {
      const u = extents[(i + 1) % 3];
      const v = extents[(i + 2) % 3];
      return 3 * inverseMass / (u * u + v * v);
    }) : [2.5 * inverseMass / descriptor.radius ** 2];
    const body = {
      ...descriptor, inverseMass, inertia, serial: serial++,
      position: [...descriptor.position],
      quaternion: [...(descriptor.quaternion ?? [0, 0, 0, 1])],
      velocity: [...(descriptor.velocity ?? zero())],
      angularVelocity: [...(descriptor.angularVelocity ?? zero())],
      correction: { inverseMass, velocity: zero(), angularVelocity: zero() },
      bounds: basis.map(() => descriptor.radius),
    };
    pose(body);
    return body;
  }
  const fixed = config.staticBoxes.map(box => bodyFrom({ ...box, shape: 'box' }));
  const bodies = config.bodies.map(bodyFrom);

  function advance(dt, all) {
    for (const body of bodies) {
      pose(body);
      accumulate(body.velocity, config.gravity, dt);
    }
    const current = new Map();
    for (let j = fixed.length; j < all.length; j++) {
      for (let i = 0; i < j; i++) {
        let a = all[i];
        let b = all[j];
        if (a.shape === 'sphere' && b.shape === 'box') [a, b] = [b, a];
        const delta = sub(b.position, a.position);
        if (!overlaps(a, b, delta)) continue;
        const hit = b.shape === 'sphere' ? sphereContact(a, b, delta) : boxes(a, b, delta);
        if (!hit?.[1].length) continue;
        const key = a.serial + ':' + b.serial;
        const friction = Math.sqrt(a.friction * b.friction);
        const bounce = Math.max(a.restitution, b.restitution);
        current.set(key, hit[1].map(([point, gap]) =>
          makeContact(a, b, hit[0], point, gap, dt, cache.get(key), friction, bounce)));
      }
    }
    const contacts = [...current.values()].flat();
    for (const { a, b, n, u, v } of contacts) {
      for (const r of [n, u, v]) apply(a, b, r, r.impulse);
    }
    for (let i = 0; i < 12; i++) {
      let change = 0;
      for (const contact of contacts) change = Math.max(change, solve(contact));
      if (change < 0.00001) break;
    }
    for (const body of bodies) integrate(body, dt);
    cache = current;
  }

  return {
    bodies,
    step(dt) {
      let slices = 1;
      const all = [...fixed, ...bodies];
      for (const a of bodies) {
        if (dot(a.velocity, a.velocity) * dt * dt < 0.075 ** 2) continue;
        for (const b of all) {
          const travel = sub(b.velocity, a.velocity);
          const count = Math.ceil(Math.sqrt(dot(travel, travel)) * dt / 0.15);
          if (count > slices && overlaps(a, b, sub(b.position, a.position), travel, dt)) {
            slices = count;
          }
        }
      }
      for (let i = 0; i < slices; i++) advance(dt / slices, all);
    },
    addBody(descriptor) {
      const body = bodyFrom(descriptor);
      bodies.push(body);
      return body;
    },
    removeBody(id) {
      const index = bodies.findIndex(body => body.id === id);
      if (index >= 0) bodies.splice(index, 1);
    },
  };
}

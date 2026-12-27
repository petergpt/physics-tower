const basis = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
const margin = .003;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const add = (a, b, s = 1) => [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]];
const scale = (a, s) => a.map(x => x * s);
const unit = a => scale(a, 1 / Math.sqrt(dot(a, a)));
const clamp = (x, h) => Math.max(-h, Math.min(h, x));
const sign = x => x < 0 ? -1 : 1;
const midpoint = (a, b) => scale(add(a, b), .5);

function radiusOn(box, axis) {
  let radius = 0;
  for (let i = 0; i < 3; i++) radius += box.halfExtents[i] * Math.abs(dot(box.axes[i], axis));
  return radius;
}

function orient(body) {
  const q = body.quaternion;
  body.axes = basis.map(axis => {
    const t = scale(cross(q, axis), 2);
    return add(add(axis, t, q[3]), cross(q, t));
  });
  body.bounds = basis.map(axis => radiusOn(body, axis));
}

function advance(body, dt) {
  body.position = add(body.position, body.velocity, dt);
  const q = body.quaternion;
  const w = body.angularVelocity;
  const next = add(q, add(cross(w, q), w, q[3]), dt * .5);
  next.push(q[3] - dt * .5 * dot(w, q));
  body.quaternion = scale(next, 1 / Math.hypot(...next));
  if (body.shape === 'box') orient(body);
}

function clip(polygon, normal, limit) {
  const result = [];
  for (const [i, a] of polygon.entries()) {
    const b = polygon[(i + 1) % polygon.length];
    const da = dot(a, normal) - limit;
    const db = dot(b, normal) - limit;
    if (da <= 0) result.push(a);
    if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
      result.push(add(a, add(b, a, -1), da / (da - db)));
    }
  }
  return result;
}

function faceContacts(reference, index, incident, normal) {
  let face = 0;
  for (let i = 1; i < 3; i++) {
    if (Math.abs(dot(incident.axes[i], normal)) > Math.abs(dot(incident.axes[face], normal))) face = i;
  }
  const axis = incident.axes[face];
  const h = incident.halfExtents;
  const center = add(incident.position, axis, -sign(dot(axis, normal)) * h[face]);
  const u = (face + 1) % 3;
  const v = (face + 2) % 3;
  let polygon = corners.map(([s, t]) =>
    add(add(center, incident.axes[u], s * h[u]), incident.axes[v], t * h[v]),
  );
  for (let i = 0; i < 3; i++) {
    if (i === index) continue;
    const side = reference.axes[i];
    const offset = dot(reference.position, side);
    const limit = reference.halfExtents[i];
    polygon = clip(clip(polygon, side, offset + limit), scale(side, -1), limit - offset);
  }
  const contacts = [];
  for (const point of polygon) {
    const depth = reference.halfExtents[index] - dot(add(point, reference.position, -1), normal);
    if (depth >= -margin) contacts.push([add(point, normal, depth * .5), depth]);
  }
  return contacts;
}

function edgeCenter(box, index, normal) {
  let center = box.position;
  for (let i = 0; i < 3; i++) {
    if (i !== index) center = add(center, box.axes[i], sign(dot(box.axes[i], normal)) * box.halfExtents[i]);
  }
  return center;
}

function edgeContact(a, b, i, j, normal) {
  const p = edgeCenter(a, i, normal);
  const q = edgeCenter(b, j, scale(normal, -1));
  const u = a.axes[i];
  const v = b.axes[j];
  const delta = add(q, p, -1);
  const d = dot(u, v);
  const x = dot(delta, u);
  const y = dot(delta, v);
  const s = clamp((x - d * y) / (1 - d * d), a.halfExtents[i]);
  const t = clamp(d * s - y, b.halfExtents[j]);
  return midpoint(add(p, u, clamp(x + d * t, a.halfExtents[i])), add(q, v, t));
}

function boxes(a, b, delta) {
  let depth = Infinity;
  let normal;
  let faceA = -1;
  let faceB = -1;
  function test(axis, i, j) {
    const offset = dot(axis, delta);
    const overlap = radiusOn(a, axis) + radiusOn(b, axis) - Math.abs(offset);
    if (overlap < -margin) return false;
    const edge = i >= 0 && j >= 0;
    const previousEdge = faceA >= 0 && faceB >= 0;
    // Prefer a face manifold when an edge axis is nearly tied.
    if (overlap < depth - (edge && !previousEdge ? .004 : 0)) {
      depth = overlap;
      normal = scale(axis, sign(offset));
      faceA = i;
      faceB = j;
    }
    return true;
  }
  for (let i = 0; i < 3; i++) {
    if (!test(a.axes[i], i, -1) || !test(b.axes[i], -1, i)) return;
  }
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const axis = cross(a.axes[i], b.axes[j]);
      if (dot(axis, axis) > 1e-8 && !test(unit(axis), i, j)) return;
    }
  }
  if (faceB < 0) return [normal, faceContacts(a, faceA, b, normal)];
  if (faceA < 0) return [normal, faceContacts(b, faceB, a, scale(normal, -1))];
  return [normal, [[edgeContact(a, b, faceA, faceB, normal), depth]]];
}

function collision(a, b) {
  const delta = add(b.position, a.position, -1);
  if (delta.some((x, i) => Math.abs(x) > a.bounds[i] + b.bounds[i] + margin)) return;
  if (b.shape === 'box') return boxes(a, b, delta);
  let point = a.position;
  if (a.shape === 'box') {
    let face = 0;
    let gap = Infinity;
    for (let i = 0; i < 3; i++) {
      const offset = dot(delta, a.axes[i]);
      const h = a.halfExtents[i];
      point = add(point, a.axes[i], clamp(offset, h));
      if (h - Math.abs(offset) < gap) {
        gap = h - Math.abs(offset);
        face = i;
      }
    }
    if (gap >= 0) {
      const axis = a.axes[face];
      const normal = scale(axis, sign(dot(delta, axis)));
      return [normal, [[add(b.position, normal, gap), b.radius + gap]]];
    }
  }
  const offset = add(b.position, point, -1);
  const distance = Math.sqrt(dot(offset, offset));
  const depth = (a.radius ?? 0) + b.radius - distance;
  if (depth < -margin) return;
  const normal = distance > 1e-9 ? scale(offset, 1 / distance) : basis[0];
  return [normal, [[add(b.position, normal, depth * .5 - b.radius), depth]]];
}

function inverseInertia(body, axis) {
  let result = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    const u = body.axes[i];
    result = add(result, u, dot(axis, u) * body.invInertia[i]);
  }
  return result;
}

function contact(a, b, point, depth, normal, prior, dt, friction) {
  const ra = add(point, a.position, -1);
  const rb = add(point, b.position, -1);
  const tangent = unit(cross(normal, basis[Math.abs(normal[0]) < .7 ? 0 : 1]));
  function row(direction) {
    const ja = cross(ra, direction);
    const jb = cross(rb, direction);
    const wa = inverseInertia(a, ja);
    const wb = inverseInertia(b, jb);
    const mass = 1 / (a.invMass + b.invMass + dot(ja, wa) + dot(jb, wb));
    return {direction, ja, jb, wa, wb, mass, impulse: 0};
  }
  const n = row(normal);
  const u = row(tangent);
  const v = row(cross(normal, tangent));
  const speed = relativeSpeed(a, b, n);
  const separation = depth < 0 ? depth / dt : Math.min(4, Math.max(0, depth - .002) * .2 / dt);
  const bounce = speed < -1.2 && depth >= 0 ? -speed * Math.max(a.restitution, b.restitution) : separation;
  // Carry contact impulses forward so deep stacks converge under gravity.
  let nearest = .055 ** 2;
  let match;
  for (const old of prior) {
    const drift = add(point, old.point, -1);
    const distance = dot(drift, drift);
    if (distance < nearest && dot(normal, old.n.direction) > .95 && !old.used) {
      nearest = distance;
      match = old;
    }
  }
  if (match) {
    match.used = true;
    n.impulse = match.n.impulse;
    const tangentImpulse = add(scale(match.u.direction, match.u.impulse), match.v.direction, match.v.impulse);
    u.impulse = dot(u.direction, tangentImpulse);
    v.impulse = dot(v.direction, tangentImpulse);
  }
  return {a, b, point, n, u, v, target: Math.max(separation, bounce), friction};
}

function relativeSpeed(a, b, row) {
  return dot(b.velocity, row.direction) + dot(b.angularVelocity, row.jb) -
    dot(a.velocity, row.direction) - dot(a.angularVelocity, row.ja);
}

function apply(a, b, row, impulse) {
  if (!impulse) return;
  for (let i = 0; i < 3; i++) {
    a.velocity[i] -= impulse * a.invMass * row.direction[i];
    b.velocity[i] += impulse * b.invMass * row.direction[i];
    a.angularVelocity[i] -= impulse * row.wa[i];
    b.angularVelocity[i] += impulse * row.wb[i];
  }
}

function solve({a, b, n, u, v, target, friction}) {
  const normal = Math.max(0, n.impulse + (target - relativeSpeed(a, b, n)) * n.mass);
  apply(a, b, n, normal - n.impulse);
  n.impulse = normal;
  const x = u.impulse - relativeSpeed(a, b, u) * u.mass;
  const y = v.impulse - relativeSpeed(a, b, v) * v.mass;
  const factor = Math.min(1, friction * normal / (Math.sqrt(x * x + y * y) || 1));
  apply(a, b, u, x * factor - u.impulse);
  apply(a, b, v, y * factor - v.impulse);
  u.impulse = x * factor;
  v.impulse = y * factor;
}

function wake(sleeping, body) {
  for (const member of sleeping.get(body) ?? []) {
    sleeping.delete(member);
    member.quiet = 0;
  }
}

function roll(body, impulse) {
  if (body.shape !== 'sphere') return;
  const w = body.angularVelocity;
  const change = .035 * body.radius * body.invInertia[0] * impulse;
  body.angularVelocity = scale(w, Math.max(0, 1 - change / (Math.sqrt(dot(w, w)) || 1)));
}

function detect(all, fixedCount, sleeping) {
  const hits = [];
  for (let j = fixedCount; j < all.length; j++) {
    const b = all[j];
    const still = sleeping.has(b);
    for (let i = 0; i < j; i++) {
      const a = all[i];
      if (still && (!a.invMass || sleeping.has(a))) continue;
      const hit = collision(a, b);
      if (!hit || !hit[1].length) continue;
      if (still || sleeping.has(a)) {
        wake(sleeping, still ? b : a);
        return detect(all, fixedCount, sleeping);
      }
      hits.push([a, b, ...hit]);
    }
  }
  return hits;
}

export function createSimulation(config) {
  let serial = 0;
  let cache = new Map();
  const sleeping = new Map();
  function makeBody(descriptor) {
    const body = {
      ...descriptor,
      position: [...descriptor.position],
      quaternion: [...descriptor.quaternion],
      velocity: [...descriptor.velocity],
      angularVelocity: [...descriptor.angularVelocity],
      invMass: 1 / descriptor.mass,
      serial: serial++,
      quiet: 0,
    };
    if (body.shape === 'box') {
      body.halfExtents = [...body.halfExtents];
      const [x, y, z] = body.halfExtents;
      body.invInertia = [y * y + z * z, x * x + z * z, x * x + y * y].map(h => 3 * body.invMass / h);
      orient(body);
    } else {
      body.axes = basis;
      body.bounds = [body.radius, body.radius, body.radius];
      body.invInertia = body.bounds.map(r => 2.5 * body.invMass / (r * r));
    }
    return body;
  }
  const fixed = config.staticBoxes.map(box => makeBody({
    ...box,
    shape: 'box',
    mass: Infinity,
    quaternion: [0, 0, 0, 1],
    velocity: [0, 0, 0],
    angularVelocity: [0, 0, 0],
  }));
  const bodies = config.bodies.map(makeBody);
  function step(dt) {
    if (bodies.length === sleeping.size) return;
    const hits = detect(fixed.concat(bodies), fixed.length, sleeping);
    const awake = bodies.filter(body => !sleeping.has(body));
    const islands = new Map(awake.map(body => [body, [body]]));
    const supported = new Set();
    const next = new Map();
    const contacts = [];
    for (const body of awake) body.velocity = add(body.velocity, config.gravity, dt);
    for (const [a, b, normal, points] of hits) {
      const group = islands.get(a);
      if (!group) supported.add(b);
      if (group && group !== islands.get(b)) {
        for (const member of islands.get(b)) {
          group.push(member);
          islands.set(member, group);
        }
      }
      const key = a.serial + ':' + b.serial;
      const prior = cache.get(key) ?? [];
      const friction = Math.sqrt(a.friction * b.friction);
      const manifold = points.map(([p, d]) => contact(a, b, p, d, normal, prior, dt, friction));
      contacts.push(...manifold);
      next.set(key, manifold);
    }
    cache = next;
    for (const {a, b, n, u, v} of contacts) {
      for (const row of [n, u, v]) apply(a, b, row, row.impulse);
    }
    for (let iteration = 0; iteration < 12; iteration++) {
      for (const c of contacts) solve(c);
    }
    for (const {a, b, n} of contacts) {
      roll(a, n.impulse);
      roll(b, n.impulse);
    }
    for (const body of awake) {
      advance(body, dt);
      const {velocity: v, angularVelocity: w} = body;
      const quiet = dot(v, v) < .025 ** 2 && dot(w, w) < .05 ** 2;
      body.quiet = quiet ? body.quiet + dt : 0;
    }
    for (const island of new Set(islands.values())) {
      if (!island.every(body => body.quiet > .4) || !island.some(body => supported.has(body))) continue;
      for (const body of island) {
        sleeping.set(body, island);
        body.velocity.fill(0);
        body.angularVelocity.fill(0);
      }
    }
  }
  return {
    bodies,
    step,
    addBody(descriptor) {
      const body = makeBody(descriptor);
      bodies.push(body);
      return body;
    },
    removeBody(id) {
      const index = bodies.findIndex(body => body.id === id);
      if (index < 0) return;
      wake(sleeping, bodies[index]);
      bodies.splice(index, 1);
    },
  };
}

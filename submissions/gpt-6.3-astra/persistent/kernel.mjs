const { abs, max, min, sign, sqrt } = Math
const zero = [0, 0, 0]
const xyz = zero.map((_, i) => zero.map((_, j) => Number(i === j)))
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
const cross = (a, b) => [
  a[1]*b[2] - a[2]*b[1],
  a[2]*b[0] - a[0]*b[2],
  a[0]*b[1] - a[1]*b[0]
]
const add = (a, b, k = 1) => [a[0]+k*b[0], a[1]+k*b[1], a[2]+k*b[2]]
const sub = (a, b) => add(a, b, -1)
const scale = (a, k) => add(zero, a, k)
const len = a => sqrt(dot(a, a))
const clip = (x, h) => min(h, max(-h, x))

// u holds unit axes, h the corresponding half lengths. A ball has no box axes.
const extent = (a, n) => a.radius || a.u.reduce((r, v, i) => r + abs(dot(n, v))*a.h[i], 0)
const local = (a, n, f) => a.u.reduce((p, v, i) => add(p, v, f(dot(n, v), a.h[i])), zero)

function contacts(a, b, hit) {
  const d = sub(a.position, b.position)
  const reach = a.sweep + b.sweep
  if (d.some((x, i) => abs(x) > a.bounds[i] + b.bounds[i] + reach)) return

  // Face normals plus either nine edge pairs or the axis to the nearest point.
  const axes = a.radius ? [sub(d, local(b, d, clip))] : a.u.flatMap(u => b.u.map(v => cross(u, v)))
  let depth = b.radius ? a.radius + b.radius : Infinity, n = xyz[1], flip
  for (const axis of b.u.concat(a.u, axes)) {
    const l = len(axis)
    if (l < 1e-7) continue
    const u = scale(axis, (dot(d, axis) < 0 ? -1 : 1) / l)
    const h = extent(a, u) + extent(b, u) - dot(d, u)
    if (h < -reach) return
    if (h < depth - .0005) [depth, n, flip] = [h, u, a.u.includes(axis)]
  }
  if (a.radius) return hit(a, b, add(a.position, n, -a.radius), n, depth)
  if (flip) [a, b, n] = [b, a, scale(n, -1)]

  // Clip the incident rectangle in cyclic order, allowing travel along n.
  const alignment = a.u.map(v => abs(dot(n, v)))
  const i = alignment.indexOf(max(...alignment))
  let poly = [add(sub(a.position, b.position), a.u[i], -sign(dot(n, a.u[i]))*a.h[i])]
  for (const j of [(i+1)%3, (i+2)%3]) {
    const v = scale(a.u[j], a.h[j])
    poly = poly.map(p => add(p, v)).concat(poly.reverse().map(p => sub(p, v)))
  }
  for (const [j, u] of b.u.entries()) {
    const slope = abs(dot(n, u))
    if (slope >= .999) continue
    for (const side of [-1, 1]) {
      const gap = p => b.h[j] + .001 + slope*reach - side*dot(p, u)
      poly = poly.flatMap((p, i) => {
        const q = poly[(i+1)%poly.length], x = gap(p), y = gap(q)
        const out = x >= 0 ? [p] : []
        if (x*y < 0) out.push(add(p, sub(q, p), x/(x-y)))
        return out
      })
    }
  }
  const plane = extent(b, n)
  for (const p of poly) {
    const h = plane - dot(p, n)
    if (h >= -reach) hit(a, b, add(b.position, p), n, h)
  }
}

const speed = (a, r) => a.im ? add(a.velocity, cross(a.angularVelocity, r)) : zero
function kick({ velocity: v, angularVelocity: w, im, I }, r, force, dt) {
  if (!im) return
  const torque = cross(r, force)
  for (let i = 0; i < 3; i++) {
    v[i] += dt*force[i]*im
    w[i] += dt*dot(torque, I[i])
  }
}

export function createSimulation(config) {
  const { bodies, staticBoxes, gravity } = structuredClone(config)
  let closing = 0

  function step(dt) {
    // Limit travel during fast contacts, with at most four internal steps.
    if (dt > .003 && dt*closing > .04) {
      step(dt/2)
      return step(dt/2)
    }
    closing = 0
    const rows = [], all = staticBoxes.concat(bodies)
    let forces, count

    function hit(a, b, p, n, d) {
      if (a.radius && d > -.003) a.angularVelocity = scale(a.angularVelocity, 1 - 2.4*dt)
      const mu = sqrt(a.friction*b.friction)
      const r = sub(p, a.position), s = sub(p, b.position)
      const relative = () => sub(speed(a, r), speed(b, s))
      const v = relative(), vn = dot(v, n)
      closing = max(closing, b.im ? len(v) : -vn)
      const bounce = vn < -1 ? -vn*max(a.restitution, b.restitution) : 0
      const goal = d < -.003 ? (d+.003)/dt : max(bounce, (d-.005)*15) + .7*d

      // Project the accumulated contact force onto the Coulomb cone. Caching
      // force keeps the supported weight consistent when the step size changes.
      const gain = -.27 / (dt*(a.im + b.im))
      const list = forces, k = count++
      let applied = zero
      rows.push(warm => {
        const f = warm ? list[k] || zero : add(applied, add(relative(), n, -goal), gain)
        const normal = max(0, dot(n, f)), tangent = add(f, n, -normal)
        const next = add(scale(n, normal), tangent, min(1, mu*normal/(len(tangent) || 1)))
        const change = sub(next, applied)
        kick(a, r, change, dt)
        kick(b, s, change, -dt)
        applied = list[k] = next
      })
    }

    // Drift to midstep, apply gravity, and build the world inverse inertia tensor.
    for (const [i, a] of all.entries()) {
      const q = a.quaternion
      a.im = a.mass ? 1/a.mass : 0
      a.h = a.halfExtents
      if (q) {
        a.position = add(a.position, a.velocity, dt/2)
        a.velocity = add(a.velocity, gravity, dt)
      } else a.velocity = a.angularVelocity = zero
      a.u = a.radius ? [] : q ? xyz.map(v => add(v, cross(q, add(cross(q, v), v, q[3])), 2)) : xyz
      a.I = xyz.map(v => a.radius ? scale(v, 2.5*a.im/a.radius**2)
        : local(a, v, (x, h) => 3*a.im*x/(dot(a.h, a.h)-h*h)))
      a.bounds = xyz.map(n => extent(a, n))
      a.sweep = .002 + 1.25*dt*(len(a.velocity) + (a.radius ? 0 : len(a.angularVelocity)))
      const pairs = (a.pairs ??= Object.create(null))
      if (q) for (let j = 0; j < i; j++) {
        forces = (pairs[all[j].id ?? j] ??= [])
        count = 0
        contacts(a, all[j], hit)
        forces.length = count
      }
    }
    for (let i = 0; i <= 4 + 480*dt; i++) {
      for (const solve of rows) solve(!i)
      if (i && bodies.every(a => len(a.velocity) + len(a.angularVelocity) < 1e-5)) break
    }
    for (const a of bodies) {
      const q = a.quaternion, w = a.angularVelocity
      const r = [...add(q, add(cross(w, q), w, q[3]), dt/2), q[3] - dot(w, q)*dt/2]
      const l = Math.hypot(...r)
      a.quaternion = r.map(x => x/l)
      a.position = add(a.position, a.velocity, dt/2)
    }
  }
  return {
    bodies,
    step,
    addBody: b => (bodies[bodies.length] = structuredClone(b)),
    removeBody(id) {
      const i = bodies.findIndex(b => b.id === id)
      if (i >= 0) bodies.splice(i, 1)
    }
  }
}

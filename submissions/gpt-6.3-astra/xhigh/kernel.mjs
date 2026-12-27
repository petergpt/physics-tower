const zero = [0, 0, 0], basis = zero.map((_, i) => zero.with(i, 1))
const skin = .002
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
const cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
const add = (a, b, s = 1) => [a[0]+b[0]*s, a[1]+b[1]*s, a[2]+b[2]*s]
const sub = (a, b) => add(a, b, -1)
const unit = (a, l = Math.hypot(...a)) => a.map(x => x/l)
const clamp = (x, h) => Math.max(-h, Math.min(h, x))
function push(v, x, s) {
  for (let i = 0; i < 3; i++) v[i] += x[i]*s
}

// Each world-space principal axis carries its half-length and inverse moment.
function frame(b) {
  const q = b.quaternion
  b.axes = b.radius ? [] : basis.map((u, i) => {
    const x = q ? add(u, cross(q, add(cross(q, u), u, q[3])), 2) : [...u]
    x.h = b.halfExtents[i]
    x.inv = 3*b.m / (b.size**2 - x.h**2)
    return x
  })
}
const inertia = (b, v) => b.radius ? add(zero, v, 2.5*b.m/b.radius**2)
  : b.axes.reduce((w, x) => add(w, x, dot(v, x)*x.inv), zero)
const span = (b, n, l) => b.radius*l || b.axes.reduce((s, x) => s + x.h*Math.abs(dot(x, n)), 0)

// Support corner, or the entire incident face in winding order.
const support = (b, n, face) => b.axes.reduce((poly, x) => {
  const side = s => poly.map(p => add(p, x, s*x.h))
  return face && face !== x ? side(1).concat(side(-1).reverse()) : side(dot(x, n) > 0 ? 1 : -1)
}, [b.position])

function collide(a, b, hit) {
  const d = sub(a.position, b.position)
  if (dot(d, d) > (a.size + b.size + skin)**2) return
  let depth = Infinity, n, u, v

  // Keep the shallowest axis, preferring a face manifold in near ties.
  function separates(x, y) {
    const axis = y ? cross(x, y) : x, l = Math.sqrt(dot(axis, axis))
    if (l < 1e-6) return
    const t = dot(axis, d), h = (span(a, axis, l) + span(b, axis, l) - Math.abs(t))/l
    if (h < -skin) return true
    if (h < depth - (y ? .001 : 0)) [depth, n, u, v] = [h, unit(axis, t < 0 ? -l : l), x, y]
  }
  if ([...b.axes, ...a.axes].some(x => separates(x))) return
  if (a.radius) {
    const r = b.axes.reduce((p, x) => add(p, x, -clamp(dot(d, x), x.h)), d)
    if (separates(r)) return
    if (!n) separates(basis[0]) // coincident spheres
    return hit(a, b, add(a.position, n, -a.radius), n, depth)
  }
  if (a.axes.some(x => b.axes.some(y => separates(x, y)))) return
  if (v) {
    // Intersect the two supporting edges projected along the normal.
    const [p] = support(a, sub(zero, n)), [q] = support(b, n), t = cross(n, v)
    return hit(a, b, add(p, u, dot(sub(q, p), t)/dot(u, t)), n, depth)
  }
  if (a.axes.includes(u)) [a, b, n] = [b, a, sub(zero, n)]
  const face = a.axes.reduce((x, y) => Math.abs(dot(x, n)) > Math.abs(dot(y, n)) ? x : y)
  let poly = support(a, sub(zero, n), face)

  // Clip the incident face against the reference face's sides.
  for (const x of b.axes) if (x !== u) for (const s of [-1, 1]) {
    const dist = p => s*dot(sub(p, b.position), x) - x.h
    poly = poly.flatMap((p, i) => {
      const q = poly.at(i-1), f = dist(p), g = dist(q)
      const out = f*g < 0 ? [add(p, sub(q, p), f/(f-g))] : []
      if (f <= 0) out.push(p)
      return out
    })
  }
  for (const p of poly) {
    const h = u.h - dot(sub(p, b.position), n)
    if (h >= -skin) hit(a, b, p, n, h)
  }
}

function body(b) {
  return {
    ...b, m: b.mass ? 1/b.mass : 0, size: b.radius || Math.hypot(...b.halfExtents),
    velocity: [...(b.velocity || zero)], angularVelocity: [...(b.angularVelocity || zero)]
  }
}

export function createSimulation(config) {
  const bodies = config.bodies.map(body), ground = config.staticBoxes.map(body)
  function advance(dt) {
    const rows = [], all = [...ground, ...bodies]
    function contact(a, b, p, n, h) {
      const r = sub(p, a.position), s = sub(p, b.position)
      const t = unit(cross(n, Math.abs(n[0]) < .8 ? basis[0] : basis[1]))
      const cache = a.cache.get(b) || [], normal = cache.length
      a.cache.set(b, cache)
      const mu = Math.sqrt(a.friction*b.friction)
      for (const x of [n, t, cross(n, t)]) {
        const y = cross(r, x), z = cross(s, x), i = inertia(a, y), j = inertia(b, z)
        const k = 1/(a.m + b.m + dot(y, i) + dot(z, j))
        const speed = (b, y) => dot(b.velocity, x) + dot(b.angularVelocity, y)
        const relative = () => speed(a, y) - speed(b, z)
        const bounce = relative() < -1 ? -relative()*Math.max(a.restitution, b.restitution) : 0
        const target = x === n ? Math.max(bounce, Math.min(2, .2*(h-skin)/dt)) : 0
        const id = cache.length
        cache.push(a.prev?.get(b)?.[id] || 0)

        // Warm start from the previous manifold, then bound total impulses.
        rows.push(warm => {
          const old = warm ? 0 : cache[id], trial = warm ? cache[id] : old + (target-relative())*k
          cache[id] = x === n ? Math.max(0, trial) : clamp(trial, mu*cache[normal])
          const df = cache[id] - old
          if (df === 0) return
          push(a.velocity, x, df*a.m)
          push(b.velocity, x, -df*b.m)
          push(a.angularVelocity, i, df)
          push(b.angularVelocity, j, -df)
        })
      }
    }
    for (const [i, a] of all.entries()) {
      frame(a)
      a.prev = a.cache
      a.cache = new Map()
      if (!a.m) continue
      push(a.velocity, config.gravity, dt)
      for (let j = 0; j < i; j++) collide(a, all[j], contact)
    }
    for (let i = 0; i <= 8; i++) for (const solve of rows) solve(!i)
    for (const b of bodies) {
      b.position = add(b.position, b.velocity, dt)
      const q = b.quaternion, w = b.angularVelocity
      const v = add(q, add(cross(w, q), w, q[3]), dt/2)
      b.quaternion = unit([...v, q[3] - dt/2*dot(w, q)])
      push(w, w, -dt*(b.radius ? 1.5 : .25))
    }
  }
  return {
    bodies,
    step(dt) {
      advance(dt/2)
      advance(dt/2)
    },
    addBody(b) {
      bodies.push(body(b))
      return bodies.at(-1)
    },
    removeBody(id) {
      const i = bodies.findIndex(b => b.id === id)
      if (i >= 0) bodies.splice(i, 1)
    }
  }
}

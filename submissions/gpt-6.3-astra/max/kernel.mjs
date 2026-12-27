const zero = [0, 0, 0], axes = [[1, 0, 0], [0, 1, 0], [0, 0, 1]], skin = .002
const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
const cross = ([x,y,z], [a,b,c]) => [y*c - z*b, z*a - x*c, x*b - y*a]
const add = (a, b, s) => a.map((x, i) => x + b[i]*s)
const sub = (a, b) => add(a, b, -1)
const scale = (a, s) => a.map(x => x*s)
const norm = a => Math.hypot(...a)
const unit = a => scale(a, 1/norm(a))
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v))
const reach = (b, n) => b.radius || b.edges.reduce((r, e) => r + Math.abs(dot(e, n)), 0)

// Each box stores its three half-edges in world coordinates. The separating
// axis of least overlap gives the normal, with close ties favouring faces.
function collide(a, b, hit) {
  const A = a.edges, B = b.edges, d = sub(b.position, a.position)
  if (d.some((x, i) => Math.abs(x) > a.span[i] + b.span[i] + skin)) return
  let depth = a.radius ? a.radius + b.radius : Infinity, n = axes[1], u, v
  function test(e, f) {
    const x = f ? cross(e, f) : e, l = Math.sqrt(dot(x, x))
    if (l < 1e-6) return
    const m = scale(x, 1/l), s = dot(d, m), h = reach(a, m) + reach(b, m) - Math.abs(s)
    if (h < depth - (f ? .005 : .0005)) [depth, n, u, v] = [h, s < 0 ? scale(m, -1) : m, e, f]
    return h < -skin
  }
  if ([...A, ...B].some(e => test(e)) || A.some(e => B.some(f => test(e, f)))) return

  // Spheres come after boxes and have no edges. The extra axis runs from
  // the closest point on the box (or the other sphere's centre) to b.
  if (b.radius) {
    const gap = A.reduce((r, e) => add(r, e, -clamp(dot(d,e)/dot(e,e), -1, 1)), d)
    return !test(gap) && hit(add(b.position, n, -b.radius), n, depth)
  }
  if (v) {
    // Intersect the two supporting edges in the contact plane.
    const edge = (b, x, s) => b.edges.reduce((p, e) =>
      e === x ? p : add(p, e, s*Math.sign(dot(e, n))), b.position)
    const p = edge(a, u, 1), q = edge(b, v, -1), m = cross(v, n)
    return hit(add(p, u, dot(sub(q, p), m)/dot(u, m)), n, depth)
  }

  // Clip the incident quad against all four sides of the reference face.
  const [r, i, m] = A.includes(u) ? [a, b, n] : [b, a, scale(n, -1)]
  const score = e => dot(e, m)**2 / dot(e, e)
  const w = i.edges.reduce((e, f) => score(e) > score(f) ? e : f)
  const [x, y] = i.edges.filter(e => e !== w)
  const c = add(i.position, w, -Math.sign(dot(w, m)))
  let poly = [-1, 1].flatMap(s => [s, -s].map(t => add(add(c, x, s), y, t)))
  for (const e of r.edges) if (e !== u) for (const s of [-1, 1]) {
    const offset = dot(e, e) - s*dot(r.position, e), gap = p => offset + s*dot(p, e)
    poly = poly.flatMap((p, j) => {
      const q = poly[(j + 1) % poly.length], l = gap(p), h = gap(q)
      return (l >= 0 ? [p] : []).concat(l*h < 0 ? [add(p, sub(q, p), l/(l-h))] : [])
    })
  }
  for (const p of poly) hit(p, n, Math.abs(dot(u, m)) - dot(sub(p, r.position), m))
}

const push = (v, x, j) => v.forEach((_, i) => v[i] += x[i]*j)
const rate = (b, x, y) => dot(b.velocity, x) + dot(b.angularVelocity, y)

// Project accumulated impulses onto the unilateral normal constraint and
// two friction bounds. Each row includes the angular response at point p.
function contact(rows, a, b, p, n, d, h, impulses) {
  if (b.radius && !a.inv) push(b.angularVelocity, b.angularVelocity, -4*h) // rolling drag
  const t = unit(cross(n, axes[Math.abs(n[0]) > .8 ? 1 : 0]))
  for (const [i, x] of [n, t, cross(n, t)].entries()) {
    const l = cross(sub(p, a.position), x), r = cross(sub(p, b.position), x)
    const ia = a.inertia(l), ib = b.inertia(r)
    const k = 1.1 / (a.inv + b.inv + dot(l, ia) + dot(r, ib))
    const speed = () => rate(b, x, r) - rate(a, x, l), v = -speed()
    const goal = i ? 0 : v > 1 ? v*Math.max(a.restitution, b.restitution) : clamp(.15*(d-.001)/h, 0, 2)
    rows.push(warm => {
      const limit = impulses[0]*Math.sqrt(a.friction*b.friction)
      const trial = impulses[i] + (warm ? 0 : (goal - speed())*k)
      const next = i ? clamp(trial, -limit, limit) : Math.max(trial, 0)
      const j = next - (warm ? 0 : impulses[i])
      impulses[i] = next
      push(a.velocity, x, -j*a.inv)
      push(b.velocity, x, j*b.inv)
      push(a.angularVelocity, ia, -j)
      push(b.angularVelocity, ib, j)
    })
  }
}

const body = b => ({...b, inv: b.mass ? 1/b.mass : 0, cache: new WeakMap(),
  velocity: [...(b.velocity || zero)], angularVelocity: [...(b.angularVelocity || zero)]})

// Half a drift on each side of the impulses gives exact ballistic translation.
function drift(b, h) {
  const {quaternion: q, angularVelocity: w} = b
  b.position = add(b.position, b.velocity, h/2)
  b.quaternion = unit(add(q, [...add(cross(w, q), w, q[3]), -dot(w, q)], h/4))
}

export function createSimulation({bodies: blocks, staticBoxes, gravity}) {
  const bodies = blocks.map(body), fixed = staticBoxes.map(body)
  return {
    bodies,
    addBody: b => bodies[bodies.push(body(b)) - 1],
    removeBody(id) {
      const i = bodies.findIndex(b => b.id === id)
      if (i >= 0) bodies.splice(i, 1)
    },
    step(dt) {
      const all = [...fixed, ...bodies]
      const speed = b => norm(b.velocity) + (b.radius ? 0 : norm(b.angularVelocity))
      let steps = Math.min(12, 1 + Math.floor(Math.max(0, ...bodies.map(speed))*dt/.09))
      const h = dt/steps
      while (steps--) {
        const rows = []
        for (const b of bodies) drift(b, h)
        for (const [i, b] of all.entries()) {
          const {quaternion: q, halfExtents: s, inv, radius} = b
          if (inv) push(b.velocity, gravity, h)
          const rotate = e => q ? add(e, cross(q, add(cross(q, e), e, q[3])), 2) : e
          b.edges = radius ? [] : axes.map((e, j) => scale(rotate(e), s[j]))
          b.span = axes.map(e => reach(b, e))
          // Apply the inverse inertia tensor in the current principal axes.
          b.inertia = t => radius ? scale(t, 2.5*inv/radius**2) : b.edges.reduce((v, e, j) =>
            add(v, e, 3*inv*dot(e, t)/(s[j]**2 * (dot(s, s) - s[j]**2))), zero)
          if (inv) for (let j = 0; j < i; j++) {
            const a = all[j], prev = b.cache.get(a) || []
            let k = 0
            collide(a, b, (p, n, d) => {
              if (d >= -skin) contact(rows, a, b, p, n, d, h, prev[k++] ??= [0, 0, 0])
            })
            prev.length = k
            b.cache.set(a, prev)
          }
        }
        // Warm start from the previous contact impulses, then relax the rows.
        for (let i = 0; i <= 12; i++) for (const solve of rows) solve(!i)
        for (const b of bodies) drift(b, h)
      }
    }
  }
}

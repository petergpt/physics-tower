const O = [0,0,0], X = [1,0,0], Y = [0,1,0], basis = [X,Y,[0,0,1]]
const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const add = (a,b,s=1) => [a[0]+s*b[0],a[1]+s*b[1],a[2]+s*b[2]]
const sub = (a,b) => add(a,b,-1)
const mul = (a,s) => add(O,a,s)
const cross = ([x,y,z],[u,v,w]) => [y*w-z*v,z*u-x*w,x*v-y*u]
const clamp = (x,h) => Math.max(-h,Math.min(x,h))
const norm = a => Math.sqrt(dot(a,a))
const unit = a => mul(a,1/norm(a))
const skin = .003

function body({velocity=O, angularVelocity=O, ...d}) {
  const h = d.halfExtents, m = d.mass ? 1/d.mass : 0
  const inertia = h?.map(x => 3*m/(dot(h,h)-x*x))
  return {...d,m,inertia,velocity:[...velocity],angularVelocity:[...angularVelocity]}
}

const extent = (b,n) => b.edges.reduce((r,e) => r+Math.abs(dot(e,n)),0)
const corner = (b,n) => b.edges.reduce((p,e) => add(p,e,Math.sign(dot(e,n))),b.position)
function prepare(b) {
  const q = b.quaternion
  if (!b.radius) {
    b.axes = q ? basis.map(e => add(e,cross(q,add(cross(q,e),e,q[3])),2)) : basis
    b.edges = b.axes.map((e,i) => mul(e,b.halfExtents[i]))
  }
  b.span = basis.map(n => b.radius || extent(b,n))
  return b
}

function collide(a,b,contact) {
  const d = sub(a.position,b.position)
  if (d.some((x,i) => Math.abs(x)>a.span[i]+b.span[i]+skin)) return
  if (a.radius) {
    const delta = b.radius ? d : b.axes.reduce((p,e,i) =>
      add(p,e,-clamp(dot(d,e),b.halfExtents[i])),d)
    const length = norm(delta), n = length ? mul(delta,1/length) : Y
    const depth = a.radius+(b.radius||0)-length
    return contact(a,b,n,add(a.position,n,depth/2-a.radius),depth)
  }

  // Separating axes. Prefer a face manifold in near ties.
  let best = [Infinity]
  function test(axis,first,second) {
    const x = dot(d,axis), overlap = extent(a,axis)+extent(b,axis)-Math.abs(x)
    if (overlap < -skin) return true
    if (overlap+(second ? .001 : 0) < best[0])
      best = [overlap,x<0 ? mul(axis,-1) : axis,first,second]
  }
  for (const box of [b,a]) for (const e of box.axes) if (test(e,box)) return
  for (const u of a.axes) for (const v of b.axes) {
    const w = cross(u,v)
    if (dot(w,w)>1e-9 && test(unit(w),u,v)) return
  }
  const [depth,n,ref,other] = best
  if (other) {
    // Intersect the two supporting edges as seen along the normal.
    const p = corner(a,mul(n,-1)), t = cross(n,other)
    const h = dot(sub(corner(b,n),p),t)/dot(ref,t)
    return contact(a,b,n,add(p,ref,h),depth)
  }
  // Clip the incident face to the four sides of the reference face.
  const inc = ref===a ? b : a, axis = ref===a ? mul(n,-1) : n
  const alignment = e => dot(e,n)**2/dot(e,e)
  const [u,v,w] = [...inc.edges].sort((i,j) => alignment(i)-alignment(j))
  const c = add(inc.position,w,-Math.sign(dot(w,axis)))
  const l = sub(c,u), r = add(c,u)
  let poly = [sub(l,v),add(l,v),add(r,v),sub(r,v)]
  for (const e of ref.edges) if (Math.abs(dot(e,n))<.01) for (const s of [-1,1]) {
    const dist = p => dot(e,e)-s*dot(e,sub(p,ref.position))
    const out = []
    let p = poly.at(-1)
    for (const q of poly) {
      const x = dist(p), y = dist(q)
      if (x*y<0) out.push(add(p,sub(q,p),x/(x-y)))
      if (y>=0) out.push(q)
      p = q
    }
    poly = out
  }
  for (const p of poly) contact(a,b,n,p,extent(ref,axis)-dot(axis,sub(p,ref.position)))
}

function push(v,f,s) {
  for (let i=0;i<3;i++) v[i]+=f[i]*s
}
function spin(b,t) {
  return b.radius ? mul(t,2.5*b.m/b.radius**2) :
    b.axes.reduce((w,e,i) => add(w,e,dot(t,e)*b.inertia[i]),O)
}

function advance(bodies,fixed,gravity,dt) {
  const solve = []
  let last
  function contact(a,b,n,p,depth) {
    if (depth < -skin) return
    const old = last.find(c => c.id===b.id && norm(sub(c.p,p))<.1)
    if (old) old.id = null
    const force = [...O], t = unit(cross(n,Math.abs(n[0])<.7 ? X : Y))
    a.points.push({id:b.id,p,force})
    let friction
    for (const dir of [n,t,cross(n,t)]) {
      const r = cross(sub(p,a.position),dir), s = cross(sub(p,b.position),dir)
      const u = spin(a,r), v = spin(b,s), mass = 1/(a.m+b.m+dot(r,u)+dot(s,v))
      const speed = () => dot(dir,a.velocity)-dot(dir,b.velocity)
        +dot(r,a.angularVelocity)-dot(s,b.angularVelocity)
      const bias = dir===n ? Math.min(0,depth)/dt + Math.max(0,
        .08*(depth-.001)/dt, -Math.max(a.restitution,b.restitution)*(speed()+1)) : 0
      let sum = 0
      // Warm-start the three constraint rows with the last contact force.
      const initial = old ? dot(dir,old.force)*dt : 0
      solve.push(warm => {
        const f = warm ? initial : sum+mass*(bias-speed())
        const next = dir===n ? Math.max(0,f) : clamp(f,friction)
        if (dir===n) friction = next*Math.sqrt(a.friction*b.friction)
        const change = next-sum
        sum = next
        push(force,dir,change/dt)
        push(a.velocity,dir,change*a.m)
        push(b.velocity,dir,-change*b.m)
        push(a.angularVelocity,u,change)
        push(b.angularVelocity,v,-change)
      })
    }
  }
  const all = fixed.concat(bodies)
  for (let i=fixed.length;i<all.length;i++) {
    const a = prepare(all[i])
    last = a.points || []
    a.points = []
    push(a.velocity,gravity,dt)
    for (let j=0;j<i;j++) collide(a,all[j],contact)
  }
  for (let i=0;i<=18;i++) for (const f of solve) f(!i)
  for (const b of bodies) {
    const q = b.quaternion, w = b.angularVelocity
    b.position = add(b.position,b.velocity,dt)
    if (b.radius && !b.points.length) push(b.position,gravity,-dt*dt/2)
    if (b.radius && b.points.length && norm(w)) push(w,w,-Math.min(1,5*dt/norm(w)))
    const next = [...add(q,add(cross(w,q),w,q[3]),dt/2),q[3]-dot(w,q)*dt/2]
    const length = Math.hypot(...next)
    b.quaternion = next.map(x => x/length)
  }
}

export function createSimulation({bodies:initial,staticBoxes,gravity}) {
  const bodies = initial.map(body), fixed = staticBoxes.map(d => prepare(body(d)))
  return {
    bodies,
    step(dt) {
      // Subdivide fast motion, ignoring bodies that have fallen past the floor.
      const speed = Math.max(...bodies.map(b => b.position[1]>-2 ? norm(b.velocity) : 0))
      const count = Math.max(1,Math.ceil(speed*dt/.07))
      for (let i=0;i<count;i++) advance(bodies,fixed,gravity,dt/count)
    },
    addBody(d) {
      bodies.push(body(d))
      return bodies.at(-1)
    },
    removeBody(id) {
      const i = bodies.findIndex(b => b.id===id)
      if (i>=0) bodies.splice(i,1)
    }
  }
}

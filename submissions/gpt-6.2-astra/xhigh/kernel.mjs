const indices = [0, 1, 2], basis = [[1,0,0], [0,1,0], [0,0,1]], skin = .003;
const dot = (a,b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
const sub = (a,b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
const length = a => Math.sqrt(dot(a,a));
const scale = (a,s) => [a[0]*s,a[1]*s,a[2]*s];
const clamp = (x,lo,hi) => Math.max(lo,Math.min(x,hi));
function accumulate(a,b,s) {
  a[0] += b[0]*s;
  a[1] += b[1]*s;
  a[2] += b[2]*s;
  return a;
}
const offset = (p,d,s) => accumulate(p.slice(0,3),d,s);
const span = (b,n) => b.radius || b.halfExtents.reduce((r,h,i) => r+h*Math.abs(dot(b.axes[i],n)),0);
function geometry(b) {
  const q = b.quaternion;
  b.axes = basis.map(e => {
    const t = cross(q,e);
    return accumulate(offset(e,t,2*q[3]),cross(q,t),2);
  });
  b.bounds = basis.map(e => span(b,e));
}
function body(d) {
  const inv = d.mass ? 1/d.mass : 0;
  const inertia = indices.map(i => d.radius ? 2.5*inv/d.radius**2 :
    3*inv/(d.halfExtents[(i+1)%3]**2 + d.halfExtents[(i+2)%3]**2));
  const b = {...d, inv, inertia, quaternion:d.quaternion || [0,0,0,1],
    velocity:[...(d.velocity || [0,0,0])], angularVelocity:[...(d.angularVelocity || [0,0,0])],
    contacts:new WeakMap()};
  geometry(b);
  return b;
}
function collide(a,b,emit) {
  const delta = sub(b.position,a.position);
  let axes = a.axes;
  if (b.radius) {
    // The closest point supplies the edge or corner normal for a sphere.
    const closest = [...delta];
    if (!a.radius) for (const i of indices) {
      const n = a.axes[i], h = a.halfExtents[i];
      accumulate(closest,n,-clamp(dot(delta,n),-h,h));
    }
    axes = [...axes,closest];
  } else {
    axes = [...axes,...b.axes,...axes.flatMap(u => b.axes.map(v => cross(u,v)))];
  }
  let best = -Infinity, normal;
  for (const axis of axes) {
    const size = length(axis);
    if (size < 1e-6) continue;
    const n = scale(axis,1/size), d = dot(n,delta), gap = Math.abs(d)-span(a,n)-span(b,n);
    if (gap>skin) return;
    if (gap>best+1e-7) {
      best = gap;
      normal = scale(n,d<0 ? -1 : 1);
    }
  }
  if (b.radius) {
    emit(offset(b.position,normal,-b.radius-best*.5),normal,-best);
    return;
  }
  // Clip each box's edges to the other box. The endpoints bound the contact patch.
  for (const [box,other] of [[a,b],[b,a]]) for (const i of indices) {
    const axis = box.axes[i], u = (i+1)%3, v = (i+2)%3;
    for (const x of [-1,1]) for (const y of [-1,1]) {
      const p = accumulate(offset(box.position,box.axes[u],x*box.halfExtents[u]),
        box.axes[v],y*box.halfExtents[v]);
      const d = sub(other.position,p);
      let lo = -box.halfExtents[i], hi = -lo;
      for (const j of indices) {
        const n = other.axes[j], t = dot(axis,n) || 1e-30, c = dot(d,n);
        const half = Math.sign(t)*(other.halfExtents[j]+skin);
        lo = Math.max(lo,(c-half)/t);
        hi = Math.min(hi,(c+half)/t);
      }
      if (lo<=hi) for (const end of [lo,hi]) emit(offset(p,axis,end),normal,-best);
    }
  }
}
function row(a,b,p,n) {
  const arm = body => cross(sub(p,body.position),n);
  const rotate = (b,j) => b.axes.reduce((s,e,i) =>
    accumulate(s,e,b.inertia[i]*dot(j,e)),[0,0,0]);
  const u = arm(a), v = arm(b), x = rotate(a,u), y = rotate(b,v);
  const mass = 1/(a.inv+b.inv+dot(u,x)+dot(v,y));
  const speed = () => dot(b.velocity,n)-dot(a.velocity,n)
    + dot(b.angularVelocity,v)-dot(a.angularVelocity,u);
  function push(j) {
    accumulate(a.velocity,n,-j*a.inv);
    accumulate(b.velocity,n,j*b.inv);
    accumulate(a.angularVelocity,x,-j);
    accumulate(b.angularVelocity,y,j);
  }
  return {speed, push, impulse:0, solve(target,lo,hi) {
    const old = this.impulse;
    this.impulse = clamp(old+(target-speed())*mass,lo,hi);
    push(this.impulse-old);
  }};
}
export function createSimulation(config) {
  const bodies = config.bodies.map(body), statics = config.staticBoxes.map(body);
  function advance(dt) {
    const all = [...statics,...bodies], contacts = [];
    for (const b of bodies) accumulate(b.velocity,config.gravity,dt);
    for (let j=statics.length;j<all.length;j++) for (let i=0;i<j;i++) {
      let a = all[i], b = all[j];
      if (a.radius && !b.radius) [a,b]=[b,a];
      const old = a.contacts.get(b) || [];
      a.contacts.delete(b);
      if (indices.some(k => Math.abs(a.position[k]-b.position[k])>a.bounds[k]+b.bounds[k]+skin))
        continue;
      const manifold = [];
      collide(a,b,(p,n,depth) => {
        if (manifold.some(c => length(sub(c.p,p)) < .012)) return;
        let t = cross(n,Math.abs(n[0])>.8 ? basis[1] : basis[0]);
        t = scale(t,1/length(t));
        const rows = [n,t,cross(n,t)].map(d => row(a,b,p,d));
        const speed = rows[0].speed();
        const bias = depth<0 ? depth/dt : .18*Math.max(0,depth-.001)/dt;
        const target = speed < -1 ? Math.max(bias,-speed*Math.sqrt(a.restitution*b.restitution)) : bias;
        const c = {p,n,rows,target,friction:Math.sqrt(a.friction*b.friction)};
        const match = old.findIndex(o => dot(o.n,n)>.99 && length(sub(o.p,p))<.055);
        if (match>=0) {
          const prev = old.splice(match,1)[0];
          rows.forEach((r,k) => r.impulse=prev.rows[k].impulse);
        }
        manifold.push(c);
        contacts.push(c);
      });
      if (manifold.length) a.contacts.set(b,manifold);
    }
    for (const c of contacts) for (const r of c.rows) r.push(r.impulse);
    for (let pass=0;pass<10;pass++) for (const {rows:[n,t,u],target,friction} of contacts) {
      n.solve(target,0,Infinity);
      const limit = friction*n.impulse;
      t.solve(0,-limit,limit);
      u.solve(0,-limit,limit);
    }
    for (const b of bodies) {
      b.position = offset(b.position,b.velocity,dt);
      const w = b.angularVelocity, q = b.quaternion;
      const next = offset(q,accumulate(cross(w,q),w,q[3]),dt*.5);
      next.push(q[3]-dt*.5*dot(w,q));
      const norm = Math.hypot(...next);
      b.quaternion = next.map(x => x/norm);
      geometry(b);
    }
  }
  return {bodies, addBody(d) {
    const b = body(d);
    bodies.push(b);
    return b;
  }, removeBody(id) {
    const i = bodies.findIndex(b => b.id===id);
    if (i>=0) bodies.splice(i,1);
  }, step(dt) {
    const travel = bodies.reduce((m,b) => b.radius ? Math.max(m,length(b.velocity)*dt/b.radius) : m,0);
    const count = clamp(Math.ceil(travel),1,8);
    for (let i=0;i<count;i++) advance(dt/count);
  }};
}

const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const cross = ([x,y,z],[u,v,w]) => [y*w-z*v,z*u-x*w,x*v-y*u]
const add = (a,b,s=1) => [a[0]+s*b[0],a[1]+s*b[1],a[2]+s*b[2]]
const sub = (a,b) => add(a,b,-1)
const scale = (a,s) => [a[0]*s,a[1]*s,a[2]*s]
const length = a => Math.sqrt(dot(a,a))
const unit = a => scale(a,1/length(a))
const clamp = (x,r) => Math.min(r,Math.max(-r,x))
const basis = [[1,0,0],[0,1,0],[0,0,1]]
const skin = .002

// Transform a diagonal operator from local to world coordinates.
const transform = (b,v,f) => b.axes.reduce((p,u,i)=>add(p,u,f(dot(u,v),i)),[0,0,0])
const span = (b,n) => b.axes.reduce((s,u,i)=>s+b.halfExtents[i]*Math.abs(dot(u,n)),0)
const support = (b,n) => add(b.position,transform(b,n,(x,i)=>Math.sign(x)*b.halfExtents[i]))

function collide(a,b,contact){
  const d=sub(b.position,a.position)
  if(a.bounds.some((r,i)=>Math.abs(d[i])>r+b.bounds[i]+skin)) return
  if(b.radius){
    const v=a.radius ? d : sub(d,transform(a,d,(x,i)=>clamp(x,a.halfExtents[i])))
    const l=length(v), overlap=b.radius+(a.radius||0)-l
    if(l<1e-9){
      // A new projectile can spawn within a displaced block.
      const gap=u=>span(a,u)-Math.abs(dot(d,u))
      const u=a.radius?basis[0]:a.axes.reduce((x,y)=>gap(x)<gap(y)?x:y)
      contact(dot(d,u)<0?scale(u,-1):u,b.position,b.radius+(a.radius||gap(u)))
    } else if(overlap>=-skin) contact(scale(v,1/l),add(b.position,v,(overlap/2-b.radius)/l),overlap)
    return
  }
  // Separating axes. Prefer a face manifold in near ties.
  let depth=Infinity,n,ref,edge
  function test(u,r,e){
    const x=dot(d,u), h=span(a,u)+span(b,u)-Math.abs(x)
    if(h < -skin) return true
    if(h+(e ? .001 : 0)<depth){
      depth=h
      n=x<0?scale(u,-1):u
      ref=r
      edge=e
    }
  }
  for(const r of [a,b]) for(const u of r.axes) if(test(u,r)) return
  for(const u of a.axes) for(const v of b.axes){
    const w=cross(u,v)
    if(length(w)>.001 && test(unit(w),u,v)) return
  }
  // Intersect the two support edges as projected onto the contact plane.
  if(edge){
    const p=support(a,n), q=support(b,scale(n,-1)), side=cross(edge,n)
    contact(n,add(add(p,ref,dot(sub(q,p),side)/dot(ref,side)),n,-depth/2),depth)
    return
  }
  // Clip the opposing face to the four sides of the reference face.
  const inc=ref===a?b:a, out=ref===a?n:scale(n,-1)
  const alignment=u=>Math.abs(dot(u,out))
  const face=inc.axes.reduce((u,v)=>alignment(u)>alignment(v)?u:v)
  const [x,y]=inc.axes.filter(u=>u!==face)
  let poly=[x,y,scale(x,-1),scale(y,-1)].map((u,i,list)=>
    support(inc,add(add(u,list[(i+1)%4]),out,-.5)))
  for(const u of ref.axes) if(alignment(u)<.5) for(const s of [u,scale(u,-1)]){
    const limit=dot(ref.position,s)+span(ref,s)
    const next=[]
    let q=poly.at(-1)
    for(const p of poly){
      const h=dot(p,s)-limit,k=dot(q,s)-limit
      if((h>0)!=(k>0)) next.push(add(p,sub(q,p),h/(h-k)))
      if(h<=0) next.push(p)
      q=p
    }
    poly=next
  }
  for(const p of poly){
    const h=span(ref,out)-dot(sub(p,ref.position),out)
    if(h>=-skin) contact(n,add(p,out,h/2),h)
  }
}

function push(a,b,s){
  for(let i=0;i<3;i++) a[i]+=b[i]*s
}

export function createSimulation({gravity,bodies:initial,staticBoxes}){
  function prepare(b){
    const h=b.halfExtents
    return {...b,axes:basis,bounds:h,inv:b.mass?1/b.mass:0,cache:[],
      inverseInertia:b.radius?basis.map(()=>2.5/b.mass/b.radius**2):
        h.map(x=>b.mass?3/b.mass/(dot(h,h)-x*x):0)}
  }
  const bodies=initial.map(prepare), fixed=staticBoxes.map(prepare)
  function advance(dt){
    const rows=[], others=[...fixed]
    for(const b of bodies){
      b.velocity=add(b.radius?b.velocity:scale(b.velocity,1-.22*dt),gravity,dt)
      b.angularVelocity=scale(b.angularVelocity,1-(b.radius?1.4:.12)*dt)
      const q=b.quaternion
      b.axes=basis.map(u=>add(u,cross(q,add(cross(q,u),u,q[3])),2))
      b.bounds=basis.map(u=>b.radius||span(b,u))
      const old=b.cache
      b.cache=[]
      for(const a of others) collide(a,b,(n,p,h)=>{
        // Match nearby contacts to warm-start the normal and two friction impulses.
        const t=unit(cross(n,Math.abs(n[0])<.8?basis[0]:basis[1]))
        const prev=old.findIndex(c=>c.a===a && dot(c.n,n)>.99 && length(sub(c.p,p))<.035)
        const impulses=prev<0?[0,0,0]:old.splice(prev,1)[0].impulses
        b.cache.push({a,p,n,impulses})
        for(const [i,u] of [n,t,cross(n,t)].entries()){
          const r=cross(sub(p,a.position),u),s=cross(sub(p,b.position),u)
          const response=(body,v)=>transform(body,v,(x,j)=>x*body.inverseInertia[j])
          const ra=response(a,r), rb=response(b,s)
          const k=a.inv+b.inv+dot(r,ra)+dot(s,rb)
          const speed=()=>dot(b.velocity,u)+dot(b.angularVelocity,s)-
            (a.inv?dot(a.velocity,u)+dot(a.angularVelocity,r):0)
          const target=i?0:Math.max(.2*Math.max(0,h-.001)/dt,
            speed() < -1 ? -speed()*Math.max(a.restitution,b.restitution):0)
          const mu=Math.sqrt(a.friction*b.friction)
          rows.push(warm=>{
            const last=impulses[i], sum=last+(target-speed())/k
            if(!warm) impulses[i]=i?clamp(sum,mu*impulses[0]):Math.max(0,sum)
            const j=warm?last:impulses[i]-last
            if(a.inv){
              push(a.velocity,u,-a.inv*j)
              push(a.angularVelocity,ra,-j)
            }
            push(b.velocity,u,b.inv*j)
            push(b.angularVelocity,rb,j)
          })
        }
      })
      others.push(b)
    }
    for(let i=-1;i<10;i++) for(const solve of rows) solve(i<0)
    for(const b of bodies){
      b.position=add(b.position,b.velocity,dt)
      const q=b.quaternion,w=b.angularVelocity
      const v=add(q,add(cross(w,q),w,q[3]),dt/2)
      v.push(q[3]-dt*dot(w,q)/2)
      const norm=Math.hypot(...v)
      b.quaternion=v.map(x=>x/norm)
    }
  }
  return {
    bodies,
    addBody(desc){
      bodies.push(prepare(desc))
      return bodies.at(-1)
    },
    step(dt){
      const speed=Math.max(...bodies.map(b=>b.position[1]>-1?length(b.velocity):0))
      const count=Math.max(1,Math.ceil(speed*dt/.10))
      for(let i=0;i<count;i++) advance(dt/count)
    },
    removeBody(id){
      const i=bodies.findIndex(b=>b.id===id)
      if(i>=0) bodies.splice(i,1)
    }
  }
}

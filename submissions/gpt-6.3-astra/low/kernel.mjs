const zero=[0,0,0], basis=[[1,0,0],[0,1,0],[0,0,1]]
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
const cross=([x,y,z],[a,b,c])=>[y*c-z*b,z*a-x*c,x*b-y*a]
const add=(a,b,s=1)=>[a[0]+s*b[0],a[1]+s*b[1],a[2]+s*b[2]]
const sub=(a,b)=>add(a,b,-1)
const scale=(a,s)=>add(zero,a,s)
const unit=a=>scale(a,1/Math.sqrt(dot(a,a)))
const clamp=(x,h)=>Math.max(-h,Math.min(h,x))
function prepare(b){
  let q=b.quaternion||[0,0,0,1]
  b.axes=basis.map(v=>add(v,cross(q,add(cross(q,v),v,q[3])),2))
  b.edges=b.axes.map((v,i)=>scale(v,b.halfExtents?.[i]||0))
  b.span=n=>b.radius||b.edges.reduce((s,e)=>s+Math.abs(dot(n,e)),0)
  b.bounds=basis.map(b.span)
  b.m=1/b.mass||0
  b.inertia=b.axes.map((v,i)=>b.radius?2.5*b.m/b.radius**2:
    3*b.m/(dot(b.halfExtents,b.halfExtents)-b.halfExtents[i]**2))
}
function collide(a,b,hit){
  let d=sub(b.position,a.position)
  if(d.some((x,i)=>Math.abs(x)>a.bounds[i]+b.bounds[i]+.002))return
  if(a.radius&&!b.radius)return collide(b,a,hit)
  if(b.radius){
    let p=a.position
    if(!a.radius)a.axes.forEach((v,i)=>p=add(p,v,clamp(dot(v,d),a.halfExtents[i])))
    let r=sub(b.position,p),l=Math.sqrt(dot(r,r)),depth=b.radius+(a.radius||0)-l
    if(depth>=-.002)hit(a,b,l?unit(r):basis[1],add(p,r,(a.radius||0)/(l||1)),depth)
    return
  }
  let depth=Infinity,n,I,J
  function test(v,i,j){
    if(dot(v,v)<1e-10)return true
    v=unit(v)
    let x=dot(d,v),h=a.span(v)+b.span(v)-Math.abs(x)
    if(h<-.002)return false
    if(h+(i>=0&&j>=0?.003:0)<depth){
      depth=h
      n=scale(v,x<0?-1:1)
      I=i
      J=j
    }
    return true
  }
  for(let i=0;i<3;i++)if(!test(a.axes[i],i,-1)||!test(b.axes[i],-1,i))return
  for(let i=0;i<3;i++)for(let j=0;j<3;j++)
    if(!test(cross(a.axes[i],b.axes[j]),i,j))return
  if(I>=0&&J>=0){
    const edge=(o,k,s)=>o.edges.reduce((p,e,i)=>i===k?p:add(p,e,s*Math.sign(dot(e,n))),o.position)
    let p=edge(a,I,1),v=a.axes[I],t=cross(b.axes[J],n)
    hit(a,b,n,add(p,v,clamp(dot(sub(edge(b,J,-1),p),t)/dot(v,t),a.halfExtents[I])),depth)
    return
  }
  if(I<0){
    ;[a,b]=[b,a]
    I=J
    n=scale(n,-1)
  }
  // Clip the incident face to the reference rectangle.
  let dots=b.axes.map(v=>Math.abs(dot(v,n))),k=dots.indexOf(Math.max(...dots))
  let c=add(b.position,b.edges[k],-Math.sign(dot(b.axes[k],n)))
  let [u,v]=b.edges.filter((_,i)=>i!==k)
  let poly=[add(c,u),sub(c,u)].flatMap((p,i)=>[add(p,v,1-2*i),add(p,v,2*i-1)])
  for(let i=0;i<3;i++)if(i!==I)for(let s of [-1,1]){
    let dist=p=>a.halfExtents[i]-s*dot(sub(p,a.position),a.axes[i])
    poly=poly.flatMap((p,j)=>{
      let q=poly[(j+1)%poly.length],x=dist(p),y=dist(q),out=x>=0?[p]:[]
      if((x>=0)!=(y>=0))out.push(add(p,sub(q,p),x/(x-y)))
      return out
    })
  }
  for(let p of poly){
    let h=a.halfExtents[I]-dot(sub(p,a.position),n)
    if(h>=-.002)hit(a,b,n,p,h)
  }
}
function accumulate(a,b,s){
  for(let i=0;i<3;i++)a[i]+=s*b[i]
}
function side(b,p,n){
  if(!b.mass)return {k:0,speed:()=>0,push:()=>{}}
  let r=cross(sub(p,b.position),n)
  let w=b.axes.reduce((x,v,i)=>add(x,v,dot(v,r)*b.inertia[i]),zero)
  return {k:b.m+dot(w,r),speed:()=>dot(b.velocity,n)+dot(b.angularVelocity,r),
    push(s){
      accumulate(b.velocity,n,b.m*s)
      accumulate(b.angularVelocity,w,s)
    }}
}
export function createSimulation(config){
  let {bodies,staticBoxes,gravity}=structuredClone(config)
  staticBoxes.forEach(prepare)
  let cache=[]
  return {bodies,addBody(b){bodies.push(b);return b},
    removeBody(id){
      let i=bodies.findIndex(b=>b.id===id)
      if(i>=0)bodies.splice(i,1)
    },
    step(dt){
      let contacts=[]
      for(let b of bodies){
        prepare(b)
        accumulate(b.velocity,gravity,dt)
      }
      function hit(a,b,n,p,h){
        let old=cache.find(c=>c.a===a&&c.b===b&&!c.used&&dot(c.n,n)>.98&&
          dot(sub(c.p,p),sub(c.p,p))<.0025)
        if(old)old.used=true
        let t=unit(cross(n,basis[Math.abs(n[0])<.8?0:1]))
        let rows=[n,t,cross(n,t)].map((v,i)=>{
          let A=side(a,p,v),B=side(b,p,v),speed=()=>B.speed()-A.speed()
          let target=i?0:Math.max(Math.min(2,.16*(h-.001)/dt),
            speed()<-.8?-speed()*Math.max(a.restitution,b.restitution):0)
          return {x:old?old.rows[i].x:0,solve(limit,warm){
            let x=warm?this.x:clamp(this.x+(target-speed())/(A.k+B.k),limit)
            if(!i)x=Math.max(0,x)
            let delta=warm?x:x-this.x
            this.x=x
            A.push(-delta)
            B.push(delta)
          }}
        })
        contacts.push({a,b,n,p,rows,mu:Math.sqrt(a.friction*b.friction)})
      }
      let all=staticBoxes.concat(bodies)
      for(let i=staticBoxes.length;i<all.length;i++)
        for(let j=0;j<i;j++)collide(all[j],all[i],hit)
      cache=contacts
      for(let k=0;k<=12;k++)for(let {rows,mu} of contacts){
        rows[0].solve(Infinity,!k)
        rows[1].solve(mu*rows[0].x,!k)
        rows[2].solve(mu*rows[0].x,!k)
      }
      for(let b of bodies){
        b.position=add(b.position,b.velocity,dt)
        let q=b.quaternion,w=b.angularVelocity
        let r=add(q,add(cross(w,q),w,q[3]),dt/2)
        r.push(q[3]-dt/2*dot(w,q))
        let len=Math.hypot(...r)
        b.quaternion=r.map(x=>x/len)
        b.angularVelocity=scale(w,b.radius?.995:.999)
      }
    }}
}

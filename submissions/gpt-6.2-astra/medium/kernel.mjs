const basis = [[1,0,0],[0,1,0],[0,0,1]];
const zero = () => [0,0,0];
const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const plus = (a,b,k=1) => [a[0]+k*b[0],a[1]+k*b[1],a[2]+k*b[2]];
const minus = (a,b) => plus(a,b,-1);
const scale = (a,k) => a.map(x=>x*k);
const clamp = (x,r) => Math.max(-r,Math.min(r,x));
function accumulate(a,b,k) {
  a[0]+=k*b[0]; a[1]+=k*b[1]; a[2]+=k*b[2];
}
const skin = .002;
function radius(b,n) {
  return b.radius ?? b.axes.reduce((s,u,i)=>s+b.halfExtents[i]*Math.abs(dot(u,n)),0);
}
function prepare(b) {
  const q=b.quaternion;
  b.axes=basis.map(u=>plus(u,cross(q,plus(cross(q,u),u,q[3])),2));
  b.bounds=basis.map(n=>radius(b,n));
}
function sphereContact(a,b,emit) {
  const d=minus(b.position,a.position);
  let p=a.position, insideNormal, insideDepth=-Infinity;
  if (!a.radius) {
    for (let i=0;i<3;i++) {
      const u=a.axes[i], t=dot(u,d), h=a.halfExtents[i];
      p=plus(p,u,clamp(t,h));
      if (Math.abs(t)-h>insideDepth) {
        insideDepth=Math.abs(t)-h;
        insideNormal=scale(u,Math.sign(t)||1);
      }
    }
  }
  const delta=minus(b.position,p), distance=Math.sqrt(dot(delta,delta));
  const gap=(distance<1e-9 && insideNormal ? insideDepth : distance)-b.radius-(a.radius||0);
  if (gap<=skin) {
    const n=distance>1e-9 ? scale(delta,1/distance) : insideNormal||basis[1];
    emit(n,plus(b.position,n,-b.radius-gap*.5),gap);
  }
}
function boxes(a,b,emit) {
  const d=minus(b.position,a.position);
  let best=-Infinity, n, face, edge;
  function test(axis,i,j) {
    const length= Math.sqrt(dot(axis,axis));
    if (length<1e-6) return true;
    const t=dot(d,axis), gap=(Math.abs(t)-radius(a,axis)-radius(b,axis))/length;
    if (gap>skin) return false;
    if (gap>best+(j==null ? .00001 : .0005)) {
      best=gap; n=scale(axis,(t<0?-1:1)/length); face=i; edge=j;
    }
    return true;
  }
  for(let i=0;i<6;i++) if(!test((i<3?a:b).axes[i%3],i)) return;
  for(let i=0;i<3;i++) for(let j=0;j<3;j++) if(!test(cross(a.axes[i],b.axes[j]),i,j)) return;
  function support(body,dir,skip) {
    return body.axes.reduce((p,u,i)=>i===skip?p:plus(p,u,Math.sign(dot(u,dir))*body.halfExtents[i]),body.position);
  }
  if(edge!=null) {
    const p=support(a,n,face), q=support(b,scale(n,-1),edge);
    const u=a.axes[face], v=b.axes[edge], r=minus(q,p), c=dot(u,v);
    const s=clamp((dot(r,u)-c*dot(r,v))/(1-c*c),a.halfExtents[face]);
    const t=clamp(c*s-dot(r,v),b.halfExtents[edge]);
    emit(n,scale(plus(plus(p,u,s),plus(q,v,t)),.5),best);
    return;
  }
  // Clip the incident face against the four sides of the reference face.
  const ref=face<3?a:b, inc=face<3?b:a, out=face<3?n:scale(n,-1);
  const dots=inc.axes.map(u=>dot(u,out));
  const magnitudes=dots.map(Math.abs), k=magnitudes.indexOf(Math.max(...magnitudes));
  const center=plus(inc.position,inc.axes[k],-Math.sign(dots[k])*inc.halfExtents[k]);
  const sides=inc.axes.map((u,i)=>scale(u,inc.halfExtents[i])).filter((_,i)=>i!==k);
  let poly=[[1,1],[-1,1],[-1,-1],[1,-1]].map(([s,t])=>plus(plus(center,sides[0],s),sides[1],t));
  for(let i=0;i<3;i++) if(i!==face%3) for(const sign of [-1,1]) {
    const u=ref.axes[i], limit=ref.halfExtents[i]+sign*dot(ref.position,u);
    const clipped=[];
    for(let j=0;j<poly.length;j++) {
      const p=poly[j], q=poly[(j+1)%poly.length];
      const x=sign*dot(p,u)-limit, y=sign*dot(q,u)-limit;
      if(x<=0) clipped.push(p);
      if(x*y<0) clipped.push(plus(p,minus(q,p),x/(x-y)));
    }
    poly=clipped;
  }
  for(const p of poly) {
    const gap=dot(minus(p,ref.position),out)-ref.halfExtents[face%3];
    if(gap<=skin) emit(n,plus(p,out,-gap*.5),gap);
  }
}
function row(a,b,p,n,previous,saved) {
  const bodies=[a,b];
  const arms=bodies.map((body,i)=>cross(minus(p,body.position),scale(n,i?1:-1)));
  const twists=arms.map((arm,i)=> {
    const body=bodies[i], w=zero();
    body.axes.forEach((u,j)=>accumulate(w,u,dot(u,arm)*body.inertia[j]));
    return w;
  });
  const mass=1/(a.inv+b.inv+dot(arms[0],twists[0])+dot(arms[1],twists[1]));
  let impulse=dot(previous,n);
  function speed() {
    return dot(b.velocity,n)-dot(a.velocity,n)+dot(a.angularVelocity,arms[0])+dot(b.angularVelocity,arms[1]);
  }
  return (target,limit,normal)=>{
    const next=target==null?impulse:Math.max(normal?0:-limit,Math.min(limit,impulse+(target-speed())*mass));
    const change=target==null?next:next-impulse;
    accumulate(saved,n,change);
    accumulate(a.velocity,n,-change*a.inv);
    accumulate(b.velocity,n,change*b.inv);
    accumulate(a.angularVelocity,twists[0],change);
    accumulate(b.angularVelocity,twists[1],change);
    return impulse=next;
  };
}
export function createSimulation(config) {
  const bodies=[], fixed=[];
  let cache=new Map(), serial=0;
  function insert(desc,list) {
    const b={quaternion:[0,0,0,1],velocity:zero(),angularVelocity:zero(),...structuredClone(desc)};
    b.inv=b.mass?1/b.mass:0;
    b.serial=serial++;
    b.inertia=basis.map((_,i)=>b.radius?2.5*b.inv/b.radius**2:
      3*b.inv/(b.halfExtents[(i+1)%3]**2+b.halfExtents[(i+2)%3]**2));
    prepare(b); list.push(b); return b;
  }
  const addBody=b=>insert(b,bodies);
  config.bodies.forEach(addBody);
  config.staticBoxes.forEach(b=>insert(b,fixed));
  function step(dt) {
    const constraints=[], nextCache=new Map(), all=[...fixed,...bodies];
    for(const b of bodies) accumulate(b.velocity,config.gravity,dt);
    for(let j=fixed.length;j<all.length;j++) for(let i=0;i<j;i++) {
      let a=all[i], b=all[j];
      if(a.position.some((v,k)=>Math.abs(v-b.position[k])>a.bounds[k]+b.bounds[k]+skin)) continue;
      if(a.radius) [a,b]=[b,a];
      const friction=Math.sqrt(a.friction*b.friction);
      const key=a.serial+','+b.serial, old=cache.get(key)||[], fresh=[];
      (b.radius?sphereContact:boxes)(a,b,(n,p,gap)=>{
        let nearest=-1, distance=.12**2;
        old.forEach((c,k)=>{
          const d=minus(c.p,p), squared=dot(d,d);
          if(squared<distance && dot(n,c.n)>.95) { nearest=k; distance=squared; }
        });
        const previous=nearest<0?zero():old.splice(nearest,1)[0].impulse, impulse=zero();
        fresh.push({p,n,impulse});
        const side=cross(n,Math.abs(n[1])<.8?basis[1]:basis[0]);
        const t=scale(side,1/Math.sqrt(dot(side,side)));
        const [normal,tangent,lateral]=[n,t,cross(n,t)].map(axis=>row(a,b,p,axis,previous,impulse));
        const at=body=>plus(body.velocity,cross(body.angularVelocity,minus(p,body.position)));
        const v=dot(minus(at(b),at(a)),n);
        const target=Math.max(-Math.max(gap,0)/dt,Math.min(3,.18*(-gap-.001)/dt),
          v<-.8?-v*Math.sqrt(a.restitution*b.restitution):-Infinity);
        constraints.push(iter=>{
          const limit=normal(iter?target:null,Infinity,true)*friction;
          tangent(iter?0:null,limit); lateral(iter?0:null,limit);
        });
      });
      if(fresh.length) nextCache.set(key,fresh);
    }
    cache=nextCache;
    for(let iter=0;iter<=10;iter++) for(const solve of constraints) solve(iter);
    for(const b of bodies) {
      accumulate(b.position,b.velocity,dt);
      const q=b.quaternion, w=b.angularVelocity;
      const xyz=plus(q,plus(cross(w,q),w,q[3]),dt*.5);
      xyz.push(q[3]-dt*.5*dot(w,q));
      b.quaternion=scale(xyz,1/Math.hypot(...xyz));
      prepare(b);
    }
  }
  return {bodies,step,addBody,removeBody(id){
    const i=bodies.findIndex(b=>b.id===id);
    if(i>=0) bodies.splice(i,1);
  }};
}

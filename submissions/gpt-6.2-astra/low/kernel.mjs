const axes = [[1,0,0],[0,1,0],[0,0,1]];
const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross = ([x,y,z],[u,v,w]) => [y*w-z*v,z*u-x*w,x*v-y*u];
const move = (a,b,k) => a.map((v,i)=>v+k*b[i]);
const sub = (a,b) => move(a,b,-1);
const scale = (a,k) => a.map(v=>v*k);
const unit = a => scale(a,1/Math.sqrt(dot(a,a)));
const clamp = (x,k) => Math.max(-k,Math.min(k,x));
function prepare(b) {
  const q=b.quaternion, v=q.slice(0,3);
  b.axis=axes.map(e=>move(e,cross(v,move(cross(v,e),e,q[3])),2));
  b.size=axes.map(e=>radius(b,e));
}
function radius(b,n) {
  return b.radius || b.axis.reduce((s,e,i)=>s+Math.abs(dot(n,e))*b.halfExtents[i],0);
}
const skin=.002;
function collide(a,b,emit) {
  const d=sub(b.position,a.position);
  if(d.some((v,i)=>Math.abs(v)>a.size[i]+b.size[i]+skin)) return;
  if(b.radius) {
    let p=a.position,n,depth;
    if(!a.radius) {
      let gap=Infinity,face;
      a.axis.forEach((e,i)=>{
        const x=dot(d,e),h=a.halfExtents[i];
        p=move(p,e,clamp(x,h));
        if(h-Math.abs(x)<gap){gap=h-Math.abs(x);face=scale(e,Math.sign(x)||1);}
      });
      if(gap>=0) return emit(face,move(b.position,face,gap),gap+b.radius);
    }
    const delta=sub(b.position,p),len=Math.sqrt(dot(delta,delta));
    depth=b.radius+(a.radius||0)-len;
    n=len?scale(delta,1/len):axes[1];
    if(depth>=-skin) emit(n,move(b.position,n,-b.radius+depth/2),depth);
    return;
  }
  let best=Infinity,n,ref,axis,edge;
  function test(e,owner,i,j) {
    const s=dot(e,d),over=radius(a,e)+radius(b,e)-Math.abs(s);
    if(over < -skin) return false;
    if(over+(owner?0:.0001)<best){best=over;n=scale(e,s>=0?1:-1);ref=owner;axis=i;edge=j;}
    return true;
  }
  for(const box of [a,b]) for(let i=0;i<3;i++) if(!test(box.axis[i],box,i)) return;
  for(let i=0;i<3;i++) for(let j=0;j<3;j++){
    const e=cross(a.axis[i],b.axis[j]);
    if(dot(e,e)>1e-9 && !test(unit(e),null,i,j)) return;
  }
  function support(box,dir,skip){
    return box.axis.reduce((p,e,i)=>i===skip?p:move(p,e,Math.sign(dot(e,dir))*box.halfExtents[i]),box.position);
  }
  if(!ref){
    const p=support(a,n,axis),q=support(b,scale(n,-1),edge);
    const u=a.axis[axis],v=b.axis[edge],r=sub(q,p),c=dot(u,v);
    const t=clamp((dot(r,u)-c*dot(r,v))/(1-c*c),a.halfExtents[axis]);
    return emit(n,move(p,u,t),best);
  }
  const inc=ref===a?b:a,out=ref===a?n:scale(n,-1);
  const align=inc.axis.map(e=>dot(e,out));
  const k=align.map(Math.abs).indexOf(Math.max(...align.map(Math.abs)));
  const center=move(inc.position,inc.axis[k],-Math.sign(align[k])*inc.halfExtents[k]);
  const sides=inc.axis.map((e,i)=>scale(e,inc.halfExtents[i])).filter((_,i)=>i!==k);
  let poly=[[1,1],[-1,1],[-1,-1],[1,-1]].map(([x,y])=>move(move(center,sides[0],x),sides[1],y));
  for(let i=0;i<3;i++) if(i!==axis) for(const sign of [-1,1]){
    const e=scale(ref.axis[i],sign),limit=dot(e,ref.position)+ref.halfExtents[i];
    const next=[];
    poly.forEach((p,j)=>{
      const q=poly[(j+1)%poly.length],x=dot(p,e)-limit,y=dot(q,e)-limit;
      if(x<=0) next.push(p);
      if((x<0 && y>0)||(x>0 && y<0)) next.push(move(p,sub(q,p),x/(x-y)));
    });
    poly=next;
  }
  for(const p of poly){
    const depth=ref.halfExtents[axis]-dot(sub(p,ref.position),out);
    if(depth>=-skin) emit(n,move(p,out,depth/2),depth);
  }
}
export function createSimulation(config){
  let serial=0,cache=new Map();
  function make(desc){
    const b=structuredClone(desc);
    b.key=serial++; b.inv=b.mass?1/b.mass:0;
    b.velocity??=[0,0,0]; b.angularVelocity??=[0,0,0]; b.quaternion??=[0,0,0,1];
    b.inertia=axes.map((_,i)=>b.radius?2.5*b.inv/b.radius**2:
      3*b.inv/(b.halfExtents[(i+1)%3]**2+b.halfExtents[(i+2)%3]**2));
    prepare(b);return b;
  }
  const bodies=config.bodies.map(make),fixed=config.staticBoxes.map(make);
  function step(dt){
    const rows=[],fresh=new Map(),all=fixed.concat(bodies);
    for(const b of bodies) b.velocity=move(b.velocity,config.gravity,dt);
    for(let j=fixed.length;j<all.length;j++) for(let i=0;i<j;i++){
      let a=all[i],b=all[j];
      if(a.radius&&!b.radius) [a,b]=[b,a];
      const key=a.key+','+b.key;
      collide(a,b,(n,p,depth)=>{
        const old=cache.get(key)||[];
        let match=-1,dist=.05**2;
        old.forEach((o,k)=>{
          const r=sub(o.p,p),s=dot(r,r);
          if(s<dist && dot(n,o.n)>.96){dist=s;match=k;}
        });
        const impulses=match<0?[0,0,0]:old.splice(match,1)[0].impulses;
        if(!fresh.has(key)) fresh.set(key,[]);
        fresh.get(key).push({p,n,impulses});
        const t=unit(cross(n,Math.abs(n[0])<.7?axes[0]:axes[2]));
        const friction=Math.sqrt(a.friction*b.friction);
        for(const [k,e] of [n,t,cross(n,t)].entries()){
          const terms=[]; let inverse=0;
          for(const [box,sgn] of [[a,-1],[b,1]]) if(box.inv){
            const linear=scale(e,sgn),moment=cross(sub(p,box.position),linear);
            const spin=box.axis.reduce((v,u,i)=>move(v,u,dot(u,moment)*box.inertia[i]),[0,0,0]);
            inverse+=box.inv+dot(moment,spin);
            terms.push([box.velocity,linear,scale(linear,box.inv)],[box.angularVelocity,moment,spin]);
          }
          const speed=()=>terms.reduce((s,[v,d])=>s+dot(v,d),0);
          const apply=f=>{for(const [v,,d] of terms) for(let l=0;l<3;l++) v[l]+=f*d[l];};
          const incoming=speed();
          const target=k?0:Math.max(Math.min(2,Math.max(0,depth-.001)*.18/dt),
            incoming < -1 ? -incoming*Math.max(a.restitution,b.restitution):0);
          rows.push({warm:()=>apply(impulses[k]),solve:()=>{
            const prev=impulses[k],f=prev+(target-speed())/inverse;
            impulses[k]=k?clamp(f,friction*impulses[0]):Math.max(0,f);
            apply(impulses[k]-prev);
          }});
        }
      });
    }
    cache=fresh;
    for(const r of rows) r.warm();
    for(let i=0;i<10;i++) for(const r of rows) r.solve();
    for(const b of bodies){
      b.position=move(b.position,b.velocity,dt);
      const q=b.quaternion,v=q.slice(0,3),w=b.angularVelocity;
      const next=move(q,[...move(cross(w,v),w,q[3]),-dot(w,v)],dt/2);
      b.quaternion=scale(next,1/Math.hypot(...next));prepare(b);
    }
  }
  return {bodies,step,addBody(d){const b=make(d);bodies.push(b);return b;},
    removeBody(id){const i=bodies.findIndex(b=>b.id===id);if(i>=0)bodies.splice(i,1);}};
}

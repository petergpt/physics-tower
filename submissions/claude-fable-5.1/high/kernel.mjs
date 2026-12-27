const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const mad=(a,b,s)=>[a[0]+b[0]*s,a[1]+b[1]*s,a[2]+b[2]*s];
const acc=(a,b,s)=>{a[0]+=b[0]*s;a[1]+=b[1]*s;a[2]+=b[2]*s;};
const scale=(a,s)=>a.map(x=>x*s);
const len=a=>Math.sqrt(dot(a,a));
const rot=(q,v)=>{const u=q.slice(0,3),t=scale(cross(u,v),2);return mad(mad(v,t,q[3]),cross(u,t),1);};
const SUB=4,SLOP=.002,BETA=.2,ITERS=8;
let M=.04,H=1/480;
const proj=(b,L)=>b.R.reduce((s,ax,k)=>s+b.halfExtents[k]*Math.abs(dot(ax,L)),0);
const local=(b,p)=>b.R.map(ax=>dot(ax,mad(p,b.position,-1)));
const world=(b,l)=>b.R.reduce((p,ax,k)=>mad(p,ax,l[k]),b.position);
const iw=(b,x)=>b.R.reduce((s,ax,k)=>mad(s,ax,b.ii[k]*dot(ax,x)),[0,0,0]);
const inside=(b,p)=>local(b,p).every((x,k)=>Math.abs(x)<=b.halfExtents[k]+M);
function pierce(b,v,n){
  const k=[0,1,2].reduce((m,j)=>Math.abs(dot(b.R[j],n))>Math.abs(dot(b.R[m],n))?j:m,0),a=dot(b.R[k],n);
  return (Math.sign(a)*b.halfExtents[k]-dot(b.R[k],mad(v,b.position,-1)))/a;
}
function makeBody(d){
  const h=d.halfExtents,I=h?h.map((_,k)=>d.mass/3*(h[(k+1)%3]**2+h[(k+2)%3]**2)):Array(3).fill(.4*d.mass*d.radius**2);
  Object.assign(d,{quaternion:d.quaternion||[0,0,0,1],velocity:d.velocity||[0,0,0],angularVelocity:d.angularVelocity||[0,0,0],
    im:d.mass>0?1/d.mass:0,rest:d.mass>0?0:1/0});
  d.ii=I.map(x=>d.im&&1/x);
  return d;
}
function prep(b,full){
  b.R=[[1,0,0],[0,1,0],[0,0,1]].map(e=>rot(b.quaternion,e));
  if(b.radius){b.ext=[b.radius,b.radius,b.radius];return;}
  b.ext=[0,1,2].map(k=>b.R.reduce((s,ax,j)=>s+b.halfExtents[j]*Math.abs(ax[k]),0));
  if(!full)return;
  b.V=[...Array(8)].map((_,i)=>world(b,b.halfExtents.map((h,k)=>i>>k&1?h:-h)));
  b.E=[];
  for(let i=0;i<8;i++)for(let k=0;k<3;k++)if(!(i>>k&1))b.E.push([b.V[i],mad(b.V[i|1<<k],b.V[i],-1)]);
}
function boxBox(a,b,add){
  const d=mad(b.position,a.position,-1),axes=[...a.R,...b.R];
  for(const i of a.R)for(const j of b.R){const c=cross(i,j),l=len(c);if(l>1e-6)axes.push(scale(c,1/l));}
  let best=-1/0,n;
  for(const L of axes){const s=Math.abs(dot(L,d))-proj(a,L)-proj(b,L);if(s>M)return;if(s>best){best=s;n=L;}}
  if(dot(n,d)<0)n=scale(n,-1);
  b.V.forEach((v,i)=>{if(inside(a,v))add(mad(v,n,pierce(a,v,n)),v,n,'v'+i);});
  a.V.forEach((v,i)=>{if(inside(b,v))add(v,mad(v,n,-pierce(b,v,scale(n,-1))),n,'w'+i);});
  a.E.forEach(([P,u],i)=>b.E.forEach(([Q,v],j)=>{
    const A=dot(u,u),B=dot(u,v),C=dot(v,v),D=dot(u,P)-dot(u,Q),E=dot(v,P)-dot(v,Q),den=A*C-B*B;
    if(den<1e-6*A*C)return;
    const s=(B*E-C*D)/den,t=(A*E-B*D)/den;
    if(s<=0||s>=1||t<=0||t>=1)return;
    const x=mad(P,u,s),y=mad(Q,v,t),df=mad(x,y,-1),dn=dot(df,n);
    if(dn>=-M&&dn<=M-best&&len(mad(df,n,-dn))<=M)add(x,y,n,'e'+i+'.'+j);
  }));
}
function sphereBox(a,b,add){
  const h=a.halfExtents,l=local(a,b.position),c=l.map((x,k)=>Math.max(-h[k],Math.min(h[k],x)));
  let q=mad(l,c,-1),dist=len(q);
  if(dist<1e-9){
    const k=[0,1,2].reduce((m,j)=>h[j]-Math.abs(l[j])<h[m]-Math.abs(l[m])?j:m,0);
    q=[0,0,0];q[k]=l[k]<0?-1:1;dist=Math.abs(l[k])-h[k];c[k]=q[k]*h[k];
  }else q=scale(q,1/dist);
  const n=a.R.reduce((p,ax,k)=>mad(p,ax,q[k]),[0,0,0]);
  if(b.radius-dist>-M)add(world(a,c),mad(b.position,n,-b.radius),n,'s');
}
function sphereSphere(a,b,add){
  const d=mad(b.position,a.position,-1),dist=len(d),n=scale(d,1/dist);
  if(a.radius+b.radius-dist>-M)add(mad(a.position,n,a.radius),mad(b.position,n,-b.radius),n,'s');
}
const vel=(c,r)=>dot(r.d,c.b.velocity)-dot(r.d,c.a.velocity)+dot(c.b.angularVelocity,r.cb)-dot(c.a.angularVelocity,r.ca);
const awake=b=>b.rest<=240;
const push=(c,r,l)=>{acc(c.a.velocity,r.d,-l*c.a.im);acc(c.a.angularVelocity,r.wa,-l);acc(c.b.velocity,r.d,l*c.b.im);acc(c.b.angularVelocity,r.wb,l);};
function row(a,b,d,ra,rb){
  const ca=cross(ra,d),cb=cross(rb,d),wa=iw(a,ca),wb=iw(b,cb);
  return {d,ca,cb,wa,wb,m:1/(a.im+b.im+dot(ca,wa)+dot(cb,wb))};
}
export function createSimulation(config){
  const g=config.gravity,statics=config.staticBoxes.map((d,i)=>makeBody({id:'s'+i,...d})),dyn=config.bodies.map(makeBody);
  statics.forEach(b=>prep(b,true));
  let prev=new Map(),contacts=[];
  function detect(){
    contacts=[];
    const all=[...statics,...dyn],next=new Map();
    for(let i=0;i<all.length;i++)for(let j=i+1;j<all.length;j++){
      let a=all[i],b=all[j];
      if(a.radius&&!b.radius)[a,b]=[b,a];
      const pk=a.id+'|'+b.id,old=prev.get(pk)||[],cur=[];
      if(!awake(a)&&!awake(b)){if(old.length)next.set(pk,old);contacts.push(...old);continue;}
      M=.04+len(mad(a.velocity,b.velocity,-1))*H*SUB;
      if([0,1,2].some(k=>Math.abs(a.position[k]-b.position[k])>a.ext[k]+b.ext[k]+M))continue;
      const pts=[],add=(pA,pB,n,key)=>{
        if(pts.some(p=>len(mad(p,pA,-1))<.02))return;
        pts.push(pA);
        const t=cross(n,Math.abs(n[0])<.5?[1,0,0]:[0,1,0]),t1=scale(t,1/len(t)),ra=mad(pA,a.position,-1),rb=mad(pB,b.position,-1);
        const c={a,b,n,la:local(a,pA),lb:local(b,pB),key,p:[0,0,0],bounce:0,
          mu:Math.sqrt(a.friction*b.friction),rows:[n,t1,cross(n,t1)].map(d=>row(a,b,d,ra,rb))};
        const o=old.find(c=>c.key===key),vn=vel(c,c.rows[0]);
        if(o&&dot(o.n,n)>.99)c.p=o.p;
        if(vn<-1)c.bounce=-Math.max(a.restitution,b.restitution)*vn;
        contacts.push(c);cur.push(c);
      };
      a.radius?sphereSphere(a,b,add):b.radius?sphereBox(a,b,add):boxBox(a,b,add);
      if(cur.length)next.set(pk,cur);
    }
    for(const [k,cs] of prev)if(!next.has(k)&&cs.some(c=>c.p[0]>0))for(const b of [cs[0].a,cs[0].b])if(b.im)b.rest=0;
    prev=next;
  }
  function substep(){
    for(const b of dyn){acc(b.velocity,g,H);b.hot=0;}
    for(const c of contacts){
      if(awake(c.a))c.b.hot=1;
      if(awake(c.b))c.a.hot=1;
      const d=dot(c.n,mad(world(c.a,c.la),world(c.b,c.lb),-1));
      c.vt=d<0?d/H:Math.max(Math.min(BETA*(d-SLOP)/H,1),c.bounce,0);
      for(let k=0;k<3;k++)push(c,c.rows[k],c.p[k]);
    }
    for(let it=0;it<ITERS;it++)for(const c of contacts)for(let k=0;k<3;k++){
      const r=c.rows[k],f=c.mu*c.p[0],l=Math.min(k?f:1/0,Math.max(k?-f:0,c.p[k]+((k?0:c.vt)-vel(c,r))*r.m));
      push(c,r,l-c.p[k]);c.p[k]=l;
    }
    for(const b of dyn){
      const v=b.velocity,w=b.angularVelocity,q=b.quaternion,qv=q.slice(0,3);
      if(dot(v,v)+dot(w,w)>1e-4&&(awake(b)||b.hot))b.rest=0;else b.rest++;
      if(!awake(b)){b.velocity=[0,0,0];b.angularVelocity=[0,0,0];continue;}
      if(b.radius)acc(w,w,-1.5*H);
      b.position=mad(b.position,v,H);
      const nq=[...mad(qv,mad(cross(w,qv),w,q[3]),H/2),q[3]-dot(w,qv)*H/2];
      b.quaternion=scale(nq,1/Math.hypot(...nq));
      prep(b,false);
    }
  }
  return {bodies:dyn,
    step(dt=1/120){
      H=dt/SUB;
      for(const b of dyn)prep(b,true);
      detect();
      for(let s=0;s<SUB;s++)substep();
    },
    addBody(d){const b=makeBody(d);dyn.push(b);return b;},
    removeBody(id){const i=dyn.findIndex(b=>b.id===id);if(i>=0)dyn.splice(i,1);}};
}

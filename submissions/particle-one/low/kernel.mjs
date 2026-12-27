const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]],
  mul=(a,s)=>[a[0]*s,a[1]*s,a[2]*s],dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],
  cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],
  len=a=>Math.sqrt(dot(a,a)),unit=a=>{const l=len(a)||1;return[a[0]/l,a[1]/l,a[2]/l]},
  clamp=(x,a,b)=>x<a?a:x>b?b:x;
const SUBS=2,ITER=8,PIT=2,SLOP=.0025,MARGIN=.005,LIN=.15,ANG=.3;
function qrot(q,v){
  const t=[2*(q[1]*v[2]-q[2]*v[1]),2*(q[2]*v[0]-q[0]*v[2]),2*(q[0]*v[1]-q[1]*v[0])];
  return[v[0]+q[3]*t[0]+q[1]*t[2]-q[2]*t[1],v[1]+q[3]*t[1]+q[2]*t[0]-q[0]*t[2],
    v[2]+q[3]*t[2]+q[0]*t[1]-q[1]*t[0]];
}
export function createSimulation(config){
  const G=config.gravity||[0,-9.81,0];
  let uid=0;
  const ax=b=>[qrot(b.quaternion,[1,0,0]),qrot(b.quaternion,[0,1,0]),qrot(b.quaternion,[0,0,1])];
  const toWorld=(b,v)=>add(add(mul(b.R[0],v[0]),mul(b.R[1],v[1])),mul(b.R[2],v[2]));
  const invI=(b,v)=>add(add(mul(b.R[0],b.invI[0]*dot(b.R[0],v)),mul(b.R[1],b.invI[1]*dot(b.R[1],v))),
    mul(b.R[2],b.invI[2]*dot(b.R[2],v)));
  function build(d){
    const q=d.quaternion||[0,0,0,1],m=d.mass||0,
      ql=Math.sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3])||1,
      h=d.shape==='sphere'?[d.radius*.7746,d.radius*.7746,d.radius*.7746]:d.halfExtents;
    const b={...d,friction:d.friction??.5,restitution:d.restitution??.03,position:[...d.position],
      quaternion:q.map(x=>x/ql),velocity:[...(d.velocity||[0,0,0])],
      angularVelocity:[...(d.angularVelocity||[0,0,0])],pv:[0,0,0],pw:[0,0,0]};
    b.invMass=m>0?1/m:0;b.key=++uid;
    b.invI=m?[3/(m*(h[1]*h[1]+h[2]*h[2])),3/(m*(h[0]*h[0]+h[2]*h[2])),
      3/(m*(h[0]*h[0]+h[1]*h[1]))]:[0,0,0];
    b.bound=d.shape==='sphere'?d.radius:len(d.halfExtents);
    b.R=ax(b);return b;
  }
  const bodies=config.bodies.map(build);
  const statics=(config.staticBoxes||[]).map((s,i)=>build({...s,id:'static'+i,mass:0,
    shape:'box',quaternion:[0,0,0,1],stat:true}));
  const support=(b,dir)=>{
    if(b.shape==='sphere')return add(b.position,mul(dir,b.radius));
    let p=[...b.position];
    for(let k=0;k<3;k++)p=add(p,mul(b.R[k],(dot(b.R[k],dir)>=0?1:-1)*b.halfExtents[k]));
    return p;
  };
  function sphereSphere(a,b,out){
    const d=sub(a.position,b.position),dist=len(d),r=a.radius+b.radius;
    if(dist>r)return;
    const n=dist>1e-6?mul(d,1/dist):[0,1,0];
    out.push({A:a,B:b,n,depth:r-dist,p:add(a.position,mul(n,-a.radius))});
  }
  function sphereBox(s,bx,out){
    const h=bx.halfExtents,e=sub(s.position,bx.position),
      l=[dot(bx.R[0],e),dot(bx.R[1],e),dot(bx.R[2],e)];
    const c=[clamp(l[0],-h[0],h[0]),clamp(l[1],-h[1],h[1]),clamp(l[2],-h[2],h[2])];
    const d=sub(l,c),dist=len(d);
    if(dist>s.radius)return;
    let nl=[0,0,0],pl=c,depth;
    if(dist>1e-6){nl=mul(d,1/dist);depth=s.radius-dist;}
    else{
      let k=0,best=Infinity;
      for(let i=0;i<3;i++)if(h[i]-Math.abs(l[i])<best){best=h[i]-Math.abs(l[i]);k=i;}
      nl[k]=l[k]<0?-1:1;pl=[...c];pl[k]=nl[k]*h[k];depth=s.radius+best;
    }
    out.push({A:s,B:bx,n:toWorld(bx,nl),depth,p:add(bx.position,toWorld(bx,pl))});
  }
  const clipSide=(poly,ax,lim)=>{
    const o=[];
    for(let i=0;i<poly.length;i++){
      const p=poly[i],q=poly[(i+1)%poly.length],dp=lim-dot(p,ax),dq=lim-dot(q,ax);
      if(dp>=0)o.push(p);
      if((dp>=0)!==(dq>=0))o.push(add(p,mul(sub(q,p),dp/(dp-dq))));
    }
    return o;
  };
  function boxStatic(b,s,out){
    const h=s.halfExtents;
    for(let i=0;i<8;i++){
      const v=add(b.position,add(add(mul(b.R[0],(i&1?1:-1)*b.halfExtents[0]),
        mul(b.R[1],(i&2?1:-1)*b.halfExtents[1])),mul(b.R[2],(i&4?1:-1)*b.halfExtents[2])));
      const l=sub(v,s.position);
      let k=0,best=Infinity;
      for(let a=0;a<3;a++){const pen=h[a]-Math.abs(l[a]);if(pen<best){best=pen;k=a;}}
      if(best<-MARGIN)continue;
      const n=[0,0,0];
      n[k]=l[k]<0?1:-1;
      out.push({A:s,B:b,n,depth:Math.max(0,best),p:v});
    }
  }
  function boxBox(a,b,out){
    const A=a.R,B=b.R,ha=a.halfExtents,hb=b.halfExtents,d=sub(a.position,b.position);
    let bestF=Infinity,bestC=Infinity,nF=null,nC=null,src=1,best,n;
    const test=(v,code)=>{
      const u=mul(v,1/(len(v)||1)),l=len(v);
      if(l<1e-4)return true;
      let ra=0,rb=0;
      for(let i=0;i<3;i++){ra+=Math.abs(dot(A[i],u))*ha[i];rb+=Math.abs(dot(B[i],u))*hb[i];}
      const s=dot(d,u),ov=ra+rb-Math.abs(s);
      if(ov<-MARGIN*.5)return false;
      const w=s<0?mul(u,-1):u;
      if(code===3){
        if(Math.abs(dot(A[0],u))>.999||Math.abs(dot(A[1],u))>.999||Math.abs(dot(A[2],u))>.999)code=1;
        else if(Math.abs(dot(B[0],u))>.999||Math.abs(dot(B[1],u))>.999||
          Math.abs(dot(B[2],u))>.999)code=2;
        else{
          if(ov<bestC){bestC=ov;nC=w;}
          return true;
        }
      }
      if(ov<bestF){bestF=ov;nF=w;src=code;}
      return true;
    };
    for(let i=0;i<3;i++)if(!test(A[i],1))return;
    for(let i=0;i<3;i++)if(!test(B[i],2))return;
    for(let i=0;i<3;i++)for(let j=0;j<3;j++)if(!test(cross(A[i],B[j]),3))return;
    if(bestC<bestF-.01){n=nC;best=bestC;src=3;}else{n=nF;best=bestF;}
    if(src===3){
      const s=a.bound<b.bound?a:b;
      return out.push({A:a,B:b,n,depth:best,p:support(s,s===a?mul(n,-1):n)});
    }
    const ref=src===1?a:b,inc=src===1?b:a,dn=src===1?mul(n,-1):n;
    let rax=0,iax=0;
    for(let i=0;i<3;i++){
      if(Math.abs(dot(ref.R[i],dn))>Math.abs(dot(ref.R[rax],dn)))rax=i;
      if(Math.abs(dot(inc.R[i],dn))>Math.abs(dot(inc.R[iax],dn)))iax=i;
    }
    const rs=dot(ref.R[rax],dn)>=0?1:-1,isg=dot(inc.R[iax],dn)>=0?-1:1;
    const rc=add(ref.position,mul(ref.R[rax],rs*ref.halfExtents[rax]));
    const side=[0,1,2].filter(i=>i!==iax),sa=[0,1,2].filter(i=>i!==rax);
    let poly=[];
    for(let i=0;i<4;i++)poly.push(add(inc.position,add(mul(inc.R[iax],isg*inc.halfExtents[iax]),
      add(mul(inc.R[side[0]],(i&1?1:-1)*inc.halfExtents[side[0]]),
        mul(inc.R[side[1]],(i&2?1:-1)*inc.halfExtents[side[1]])))));
    for(const k of sa){
      const u=ref.R[k],hl=ref.halfExtents[k]+.002,base=dot(ref.position,u);
      poly=clipSide(clipSide(poly,u,base+hl),mul(u,-1),hl-base);
      if(!poly.length)break;
    }
    let pts=[];
    for(const p of poly){
      const dp=dot(sub(rc,p),dn);
      if(dp>=-MARGIN)pts.push([p,Math.max(0,dp)]);
    }
    if(pts.length>4){
      const keep=[];
      for(const k of sa){
        const pr=pts.map(q=>dot(q[0],ref.R[k]));
        keep.push(pts[pr.indexOf(Math.min(...pr))],pts[pr.indexOf(Math.max(...pr))]);
      }
      pts=keep;
    }
    if(!pts.length)pts=[[mul(add(support(a,mul(n,-1)),support(b,n)),.5),best]];
    for(const[p,dep]of pts)out.push({A:a,B:b,n,depth:dep,p});
  }
  function pairContacts(list){
    const o=statics.concat(bodies),n=o.length;
    for(let i=0;i<n;i++)for(let j=i+1;j<n;j++){
      const a=o[i],b=o[j];
      if(!a.invMass&&!b.invMass)continue;
      const dx=a.position[0]-b.position[0],dy=a.position[1]-b.position[1],
        dz=a.position[2]-b.position[2],r=a.bound+b.bound+.02;
      if(dx*dx+dy*dy+dz*dz>r*r)continue;
      if(a.shape==='sphere')b.shape==='sphere'?sphereSphere(a,b,list):sphereBox(a,b,list);
      else if(b.shape==='sphere')sphereBox(b,a,list);
      else if(a.stat)boxStatic(b,a,list);
      else boxBox(a,b,list);
    }
    return list;
  }
  const mkDir=(c,d,A,B)=>{
    const kA=cross(c.rA,d),kB=cross(c.rB,d),ia=invI(A,kA),ib=invI(B,kB);
    return{d,kA,kB,ia,ib,
      k:A.invMass+B.invMass+dot(d,cross(ia,c.rA))+dot(d,cross(ib,c.rB))};
  };
  const rel=(c,i,p)=>{
    const s=c.dir[i],A=c.A,B=c.B,d=s.d,V=p?A.pv:A.velocity,W=p?A.pw:A.angularVelocity,
      V2=p?B.pv:B.velocity,W2=p?B.pw:B.angularVelocity;
    return d[0]*(V[0]-V2[0])+d[1]*(V[1]-V2[1])+d[2]*(V[2]-V2[2])+dot(W,s.kA)-dot(W2,s.kB);
  };
  function push(c,i,j){
    const s=c.dir[i],d=s.d,A=c.A,B=c.B,a=c.pseudo;
    const V=a?A.pv:A.velocity,W=a?A.pw:A.angularVelocity,
      V2=a?B.pv:B.velocity,W2=a?B.pw:B.angularVelocity;
    if(A.invMass){
      V[0]+=d[0]*j*A.invMass;V[1]+=d[1]*j*A.invMass;V[2]+=d[2]*j*A.invMass;
      W[0]+=s.ia[0]*j;W[1]+=s.ia[1]*j;W[2]+=s.ia[2]*j;
    }
    if(B.invMass){
      V2[0]-=d[0]*j*B.invMass;V2[1]-=d[1]*j*B.invMass;V2[2]-=d[2]*j*B.invMass;
      W2[0]-=s.ib[0]*j;W2[1]-=s.ib[1]*j;W2[2]-=s.ib[2]*j;
    }
  }
  let warm=new Map();
  function prepare(list,h){
    for(const c of list){
      const A=c.A,B=c.B,n=c.n;
      c.rA=sub(c.p,A.position);c.rB=sub(c.p,B.position);
      const t1=Math.abs(n[1])<.9?unit(cross(n,[0,1,0])):unit(cross(n,[1,0,0]));
      c.pseudo=false;
      c.dir=[mkDir(c,n,A,B),mkDir(c,t1,A,B),mkDir(c,cross(n,t1),A,B)];
      c.nImp=0;c.j1=0;c.j2=0;c.pi=0;
      const old=warm.get(A.key*512+B.key);
      if(old)for(const o of old)if(len(sub(o.p,c.p))<.04){
        c.nImp=o.nImp;c.j1=o.j1;c.j2=o.j2;
        push(c,0,c.nImp);push(c,1,c.j1);push(c,2,c.j2);
        break;
      }
      c.pb=c.depth>SLOP?Math.min(.25,.2/h*(c.depth-SLOP)):0;
      c.mu=Math.sqrt(A.friction*B.friction);
      const vn=rel(c,0),e=Math.max(A.restitution,B.restitution);
      c.b=vn<-1?-e*vn:0;
    }
    return list.filter(c=>c.dir[0].k>1e-9);
  }
  function solve(list){
    for(let it=0;it<ITER;it++)for(const c of list){
      const jn=Math.max(c.nImp-(rel(c,0)-c.b)/c.dir[0].k,0);
      push(c,0,jn-c.nImp);c.nImp=jn;
      let a1=c.j1-rel(c,1)/c.dir[1].k,a2=c.j2-rel(c,2)/c.dir[2].k;
      const mu=c.mu*c.nImp,m=Math.sqrt(a1*a1+a2*a2);
      if(m>mu){const s=mu/(m||1);a1*=s;a2*=s;}
      push(c,1,a1-c.j1);push(c,2,a2-c.j2);c.j1=a1;c.j2=a2;
    }
  }
  function psolve(list){
    for(const c of list)c.pseudo=true;
    for(let it=0;it<PIT;it++)for(const c of list){
      if(!c.pb)continue;
      const j=Math.max(c.pi+(c.pb-rel(c,0,1))/c.dir[0].k,0);
      push(c,0,j-c.pi);c.pi=j;
    }
  }
  function step(dt){
    const h=dt/SUBS,ld=1/(1+LIN*h),ad=1/(1+ANG*h);
    for(let s=0;s<SUBS;s++){
      for(const b of bodies){
        const v=b.velocity,w=b.angularVelocity;
        v[0]=(v[0]+G[0]*h)*ld;v[1]=(v[1]+G[1]*h)*ld;v[2]=(v[2]+G[2]*h)*ld;
        w[0]*=ad;w[1]*=ad;w[2]*=ad;
        if(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]<.004)v[0]*=.75,v[1]*=.75,v[2]*=.75;
        if(w[0]*w[0]+w[1]*w[1]+w[2]*w[2]<.02)w[0]*=.75,w[1]*=.75,w[2]*=.75;
        b.pv[0]=b.pv[1]=b.pv[2]=b.pw[0]=b.pw[1]=b.pw[2]=0;
      }
      const list=prepare(pairContacts([]),h);
      solve(list);psolve(list);
      warm=new Map();
      for(const c of list){
        const k=c.A.key*512+c.B.key;
        warm.has(k)?warm.get(k).push(c):warm.set(k,[c]);
      }
      for(const b of bodies){
        const v=[b.velocity[0]+b.pv[0],b.velocity[1]+b.pv[1],b.velocity[2]+b.pv[2]],
          w=[b.angularVelocity[0]+b.pw[0],b.angularVelocity[1]+b.pw[1],
            b.angularVelocity[2]+b.pw[2]],
          p=b.position,q=b.quaternion,k=.5*h;
        p[0]+=v[0]*h;p[1]+=v[1]*h;p[2]+=v[2]*h;
        const nx=q[0]+k*(w[0]*q[3]+w[1]*q[2]-w[2]*q[1]),
          ny=q[1]+k*(w[1]*q[3]+w[2]*q[0]-w[0]*q[2]),
          nz=q[2]+k*(w[2]*q[3]+w[0]*q[1]-w[1]*q[0]),
          nw=q[3]+k*(-w[0]*q[0]-w[1]*q[1]-w[2]*q[2]),
          ql=Math.sqrt(nx*nx+ny*ny+nz*nz+nw*nw)||1;
        q[0]=nx/ql;q[1]=ny/ql;q[2]=nz/ql;q[3]=nw/ql;
        b.R=ax(b);
      }
    }
  }
  return{
    bodies,step,
    addBody(d){const b=build(d);bodies.push(b);return b;},
    removeBody(id){const i=bodies.findIndex(b=>b.id===id);if(i>=0)bodies.splice(i,1);},
  };
}

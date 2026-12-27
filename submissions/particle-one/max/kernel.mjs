const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]];
const mul=(a,s)=>[a[0]*s,a[1]*s,a[2]*s];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const cl=(v,a,b)=>v<a?a:v>b?b:v;
const len=a=>Math.hypot(a[0],a[1],a[2]);
const put=(o,i,x,y,z)=>{o[i]=x;o[i+1]=y;o[i+2]=z;};
const toW=(b,v)=>[b.ax[0][0]*v[0]+b.ax[1][0]*v[1]+b.ax[2][0]*v[2],
  b.ax[0][1]*v[0]+b.ax[1][1]*v[1]+b.ax[2][1]*v[2],
  b.ax[0][2]*v[0]+b.ax[1][2]*v[1]+b.ax[2][2]*v[2]];
function axesOf(q){
  const[x,y,z,w]=q;
  return[[1-2*(y*y+z*z),2*(x*y+z*w),2*(x*z-y*w)],
    [2*(x*y-z*w),1-2*(x*x+z*z),2*(y*z+x*w)],
    [2*(x*z+y*w),2*(y*z-x*w),1-2*(x*x+y*y)]];
}
function ivF(b,x,y,z,o,i){
  const A=b.ax,v=b.iv;
  const l0=(x*A[0][0]+y*A[0][1]+z*A[0][2])*v[0];
  const l1=(x*A[1][0]+y*A[1][1]+z*A[1][2])*v[1];
  const l2=(x*A[2][0]+y*A[2][1]+z*A[2][2])*v[2];
  for(let k=0;k<3;k++)o[i+k]=A[0][k]*l0+A[1][k]*l1+A[2][k]*l2;
}
function make(d,fixed){
  const b={id:d.id,shape:d.shape,halfExtents:d.halfExtents,radius:d.radius,mass:d.mass,
    friction:d.friction,restitution:d.restitution,he:d.halfExtents,
    p:[...d.position],q:[...(d.quaternion||[0,0,0,1])],
    v:[...(d.velocity||[0,0,0])],w:[...(d.angularVelocity||[0,0,0])]};
  b.position=b.p;b.quaternion=b.q;b.velocity=b.v;b.angularVelocity=b.w;
  b.ax=axesOf(b.q);
  const h=b.he,m=d.mass,r=d.radius;
  b.im=fixed?0:1/m;
  b.iv=fixed?[0,0,0]:d.shape==='sphere'?[2.5/(m*r*r),2.5/(m*r*r),2.5/(m*r*r)]
    :[3/(m*(h[1]*h[1]+h[2]*h[2])),3/(m*(h[0]*h[0]+h[2]*h[2])),3/(m*(h[0]*h[0]+h[1]*h[1]))];
  b.rad=d.shape==='sphere'?r:len(h);
  return b;
}
const pool=[];
let np=0;
function ct(){
  let c=pool[np];
  if(!c)c=pool[np]={p:[0,0,0],n:[0,0,0],ra:[0,0,0],rb:[0,0,0],j:[0,0,0],
    f:new Float64Array(30)};
  np++;
  return c;
}
function push(c,a,b,p,n,dep){
  c.a=a;c.b=b;c.dep=dep;
  put(c.p,0,p[0],p[1],p[2]);
  put(c.n,0,n[0],n[1],n[2]);
}
function sphereBox(bx,sp){
  const h=bx.he,r=sp.radius,d=sub(sp.p,bx.p),q=[0,0,0];
  const l=[dot(d,bx.ax[0]),dot(d,bx.ax[1]),dot(d,bx.ax[2])];
  let k=-1,best=1e9,ins=1;
  for(let i=0;i<3;i++){const e=h[i]-Math.abs(l[i]);q[i]=cl(l[i],-h[i],h[i]);
    if(q[i]!==l[i])ins=0;else if(e<best){best=e;k=i;}}
  let n,dep,cp=q;
  if(ins){const s=l[k]<0?-1:1;cp[k]=s*h[k];n=mul(bx.ax[k],s);dep=r+best;}
  else{const dv=sub(l,q),dl=len(dv);if(dl>=r||dl<1e-9)return;dep=r-dl;n=mul(toW(bx,dv),1/dl);}
  push(ct(),bx,sp,add(bx.p,toW(bx,cp)),n,dep);
}
function sphereSphere(a,b){
  const d=sub(b.p,a.p),dl=len(d),r=a.radius+b.radius;
  if(dl>=r)return;
  const n=dl>1e-9?mul(d,1/dl):[0,1,0];
  push(ct(),a,b,add(a.p,mul(n,a.radius-(r-dl)*.5)),n,r-dl);
}
function boxBox(A,B){
  const d=sub(B.p,A.p),ha=A.he,hb=B.he,Ax=A.ax,Bx=B.ax,axes=[Ax,Bx],hes=[ha,hb];
  let best=1e9,ref=0,idx=0,sg=1;
  for(let i=0;i<6;i++){
    const oi=i<3?0:1,ax=axes[oi][i%3];
    let rad=0;
    for(let m=0;m<3;m++)rad+=Math.abs(dot(ax,axes[oi?0:1][m]))*hes[oi?0:1][m];
    const s=(oi?-1:1)*dot(d,ax),ov=hes[oi][i%3]+rad-Math.abs(s);
    if(ov<=0)return;
    if(ov<best){best=ov;ref=oi;idx=i%3;sg=s<0?-1:1;}
  }
  const R=ref?B:A,I=ref?A:B,nr=mul(R.ax[idx],sg),hf=R.he[idx];
  let j=0,md=0;
  for(let k=0;k<3;k++){const v=dot(I.ax[k],nr);if(Math.abs(v)>Math.abs(md)){md=v;j=k;}}
  const u=I.ax[(j+1)%3],v2=I.ax[(j+2)%3],hu=I.he[(j+1)%3],hv=I.he[(j+2)%3];
  const c=add(I.p,mul(I.ax[j],(md>0?-1:1)*I.he[j]));
  const pu=mul(u,hu),pv=mul(v2,hv);
  let poly=[add(add(c,pu),pv),add(sub(c,pu),pv),sub(sub(c,pu),pv),sub(add(c,pu),pv)];
  for(let m=0;m<3;m++){
    if(m===idx)continue;
    for(let si=0;si<2;si++){
      const nm=mul(R.ax[m],si?1:-1),off=R.he[m],res=[];
      for(let i=0;i<poly.length;i++){
        const p=poly[i],q=poly[(i+1)%poly.length];
        const dp=dot(sub(p,R.p),nm)-off,dq=dot(sub(q,R.p),nm)-off;
        if(dp<=0)res.push(p);
        if(dp*dq<0)res.push(add(p,mul(sub(q,p),dp/(dp-dq))));
      }
      poly=res;
      if(!poly.length)return;
    }
  }
  const nw=ref?mul(nr,-1):nr;
  for(const p of poly){
    const sep=dot(sub(p,R.p),nr)-hf;
    if(sep<0)push(ct(),A,B,p,nw,-sep);
  }
}
export function createSimulation(config){
  const G=config.gravity,SUB=4,ITER=8,SLOP=.005;
  const bodies=config.bodies.map(d=>make(d,0));
  const statics=(config.staticBoxes||[]).map((s,i)=>make({id:'s'+i,shape:'box',mass:1,
    position:s.position,halfExtents:s.halfExtents,quaternion:[0,0,0,1],velocity:[0,0,0],
    angularVelocity:[0,0,0],friction:s.friction,restitution:s.restitution},1));
  const all=bodies.concat(statics);
  let cache=new Map();
  function prep(c){
    const a=c.a,b=c.b,f=c.f,n=c.n,ra=c.ra,rb=c.rb,p=c.p;
    put(ra,0,p[0]-a.p[0],p[1]-a.p[1],p[2]-a.p[2]);
    put(rb,0,p[0]-b.p[0],p[1]-b.p[1],p[2]-b.p[2]);
    let t1,t2,t3;
    if(Math.abs(n[0])<.7){t1=0;t2=n[2];t3=-n[1];}else{t1=-n[2];t2=0;t3=n[0];}
    const tl=Math.hypot(t1,t2,t3)||1;
    t1/=tl;t2/=tl;t3/=tl;
    for(let k=0;k<3;k++){
      let ax0,ax1,ax2;
      if(!k){ax0=n[0];ax1=n[1];ax2=n[2];}
      else if(k===1){ax0=t1;ax1=t2;ax2=t3;}
      else{ax0=n[1]*t3-n[2]*t2;ax1=n[2]*t1-n[0]*t3;ax2=n[0]*t2-n[1]*t1;}
      const o=k*10;
      put(f,o,ax0,ax1,ax2);
      const cx=ra[1]*ax2-ra[2]*ax1,cy=ra[2]*ax0-ra[0]*ax2,cz=ra[0]*ax1-ra[1]*ax0;
      const dx=rb[1]*ax2-rb[2]*ax1,dy=rb[2]*ax0-rb[0]*ax2,dz=rb[0]*ax1-rb[1]*ax0;
      ivF(a,cx,cy,cz,f,o+3);ivF(b,dx,dy,dz,f,o+6);
      f[o+9]=a.im+b.im+cx*f[o+3]+cy*f[o+4]+cz*f[o+5]+dx*f[o+6]+dy*f[o+7]+dz*f[o+8];
    }
    c.mu=Math.sqrt((a.friction||0)*(b.friction||0));
    const av=a.v,aw=a.w,bv=b.v,bw=b.w;
    const vn=(bv[0]+bw[1]*rb[2]-bw[2]*rb[1]-av[0]-aw[1]*ra[2]+aw[2]*ra[1])*n[0]
      +(bv[1]+bw[2]*rb[0]-bw[0]*rb[2]-av[1]-aw[2]*ra[0]+aw[0]*ra[2])*n[1]
      +(bv[2]+bw[0]*rb[1]-bw[1]*rb[0]-av[2]-aw[0]*ra[1]+aw[1]*ra[0])*n[2];
    c.vt=vn<-.5?-Math.max(a.restitution||0,b.restitution||0)*vn:0;
  }
  function step(dt){
    const h=dt/SUB,N=all.length;
    for(let s=0;s<SUB;s++){
      for(const b of bodies){
        const v=b.v;
        v[0]+=G[0]*h;v[1]+=G[1]*h;v[2]+=G[2]*h;
      }
      np=0;
      const pairs=[];
      for(let i=0;i<N;i++)for(let j=i+1;j<N;j++){
        const a=all[i],b=all[j];
        if(!a.im&&!b.im)continue;
        const dx=b.p[0]-a.p[0],dy=b.p[1]-a.p[1],dz=b.p[2]-a.p[2],rr=a.rad+b.rad;
        if(dx*dx+dy*dy+dz*dz>rr*rr)continue;
        const s0=np,key=i*N+j,prev=cache.get(key);
        if(a.shape==='sphere'){
          if(b.shape==='sphere')sphereSphere(a,b);else sphereBox(b,a);
        }else if(b.shape==='sphere')sphereBox(a,b);
        else boxBox(a,b);
        for(let k=s0;k<np;k++){
          const c=pool[k],cj=c.j;
          cj[0]=0;cj[1]=0;cj[2]=0;
          if(prev)for(let q=0;q<prev.length;q+=9){
            const ex=c.p[0]-prev[q],ey=c.p[1]-prev[q+1],ez=c.p[2]-prev[q+2];
            if(ex*ex+ey*ey+ez*ez<.0025&&c.n[0]*prev[q+3]+c.n[1]*prev[q+4]
              +c.n[2]*prev[q+5]>.9){cj[0]=prev[q+6];cj[1]=prev[q+7];cj[2]=prev[q+8];break;}
          }
          prep(c);
        }
        if(np>s0)pairs.push(key,s0,np);
      }
      for(let k=0;k<np;k++){
        const c=pool[k],f=c.f,av=c.a.v,aw=c.a.w,bv=c.b.v,bw=c.b.w,aim=c.a.im,bim=c.b.im;
        for(let m=0;m<3;m++){
          const o=m*10,j=c.j[m];
          if(!j)continue;
          av[0]-=f[o]*j*aim;av[1]-=f[o+1]*j*aim;av[2]-=f[o+2]*j*aim;
          aw[0]-=f[o+3]*j;aw[1]-=f[o+4]*j;aw[2]-=f[o+5]*j;
          bv[0]+=f[o]*j*bim;bv[1]+=f[o+1]*j*bim;bv[2]+=f[o+2]*j*bim;
          bw[0]+=f[o+6]*j;bw[1]+=f[o+7]*j;bw[2]+=f[o+8]*j;
        }
      }
      for(let it=0;it<ITER;it++){
        for(let k=0;k<np;k++){
          const c=pool[k],f=c.f,ra=c.ra,rb=c.rb,j=c.j,av=c.a.v,aw=c.a.w,bv=c.b.v,bw=c.b.w;
          const vx=bv[0]+bw[1]*rb[2]-bw[2]*rb[1]-av[0]-aw[1]*ra[2]+aw[2]*ra[1];
          const vy=bv[1]+bw[2]*rb[0]-bw[0]*rb[2]-av[1]-aw[2]*ra[0]+aw[0]*ra[2];
          const vz=bv[2]+bw[0]*rb[1]-bw[1]*rb[0]-av[2]-aw[0]*ra[1]+aw[1]*ra[0];
          for(let m=0;m<3;m++){
            const o=m*10,ax0=f[o],ax1=f[o+1],ax2=f[o+2],old=j[m];
            let dj=old+((m?0:c.vt)-(vx*ax0+vy*ax1+vz*ax2))/f[o+9];
            if(m){const lim=c.mu*j[0];dj=cl(dj,-lim,lim);}else dj=dj>0?dj:0;
            j[m]=dj;
            dj-=old;
            if(!dj)continue;
            av[0]-=ax0*dj*c.a.im;av[1]-=ax1*dj*c.a.im;av[2]-=ax2*dj*c.a.im;
            aw[0]-=f[o+3]*dj;aw[1]-=f[o+4]*dj;aw[2]-=f[o+5]*dj;
            bv[0]+=ax0*dj*c.b.im;bv[1]+=ax1*dj*c.b.im;bv[2]+=ax2*dj*c.b.im;
            bw[0]+=f[o+6]*dj;bw[1]+=f[o+7]*dj;bw[2]+=f[o+8]*dj;
          }
        }
      }
      cache=new Map();
      for(let i=0;i<pairs.length;i+=3){
        const s0=pairs[i+1],e=pairs[i+2],arr=new Float64Array((e-s0)*9);
        for(let k=s0;k<e;k++){
          const c=pool[k],o=(k-s0)*9;
          put(arr,o,c.p[0],c.p[1],c.p[2]);put(arr,o+3,c.n[0],c.n[1],c.n[2]);
          put(arr,o+6,c.j[0],c.j[1],c.j[2]);
        }
        cache.set(pairs[i],arr);
      }
      for(let k=0;k<np;k++){
        const c=pool[k],e=Math.min((c.dep-SLOP)*.2,.01)+Math.min(Math.max(0,c.dep-.05)*.5,.04);
        if(e<=0)continue;
        const a=c.a,b=c.b,s=e/(a.im+b.im),n=c.n;
        for(let i=0;i<3;i++){a.p[i]-=n[i]*s*a.im;b.p[i]+=n[i]*s*b.im;}
      }
      for(const b of bodies){
        const v=b.v,w=b.w,q=b.q,p=b.p;
        if(dot(v,v)+dot(w,w)<.05)for(let i=0;i<3;i++){v[i]*=.98;w[i]*=.96;}
        for(let i=0;i<3;i++)p[i]+=v[i]*h;
        const hh=h*.5,qx=q[0],qy=q[1],qz=q[2],qw=q[3];
        q[0]+=(w[0]*qw+w[1]*qz-w[2]*qy)*hh;q[1]+=(w[1]*qw+w[2]*qx-w[0]*qz)*hh;
        q[2]+=(w[2]*qw+w[0]*qy-w[1]*qx)*hh;q[3]+=(-w[0]*qx-w[1]*qy-w[2]*qz)*hh;
        const ql=Math.hypot(q[0],q[1],q[2],q[3])||1;
        q[0]/=ql;q[1]/=ql;q[2]/=ql;q[3]/=ql;
        b.ax=axesOf(q);
      }
    }
  }
  return {bodies,step,
    addBody(d){const b=make(d,0);bodies.push(b);all.push(b);cache=new Map();return b;},
    removeBody(id){
      for(let i=bodies.length-1;i>=0;i--)if(bodies[i].id===id)bodies.splice(i,1);
      for(let i=all.length-1;i>=0;i--)if(all[i].id===id)all.splice(i,1);
      cache=new Map();
    }};
}

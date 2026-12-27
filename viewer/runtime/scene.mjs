// Supplied scene and input adapter only. This file contains no physics solver.
export const STEP=1/120;
export const BLOCK=Object.freeze({x:2.34,y:.5,z:.74,radius:.035});
export const ORIGIN=Object.freeze({x:0,y:1.05,z:6.2});
export const COLORS=['#779e91','#a8bfa0','#d9b965','#d38b64','#c36c53','#759da6','#93b4b0','#bdb28f','#d8ad78','#bd765d'];
let factory;
export async function initializePhysics(){({createSimulation:factory}=await import('./kernel.mjs'));}
export function makeConfig(){
  const bodies=[];
  for(let layer=0;layer<10;layer++)for(let column=0;column<3;column++){
    const cross=layer%2===1,offset=(column-1)*.79;
    bodies.push({id:'block-'+bodies.length,shape:'box',halfExtents:[1.17,.25,.37],mass:1,
      position:[cross?offset:0,.25+layer*.501,cross?0:offset],quaternion:[0,cross?Math.SQRT1_2:0,0,cross?Math.SQRT1_2:1],
      velocity:[0,0,0],angularVelocity:[0,0,0],friction:.52,restitution:.03});
  }
  return {gravity:[0,-9.81,0],bodies,staticBoxes:[
    {position:[0,-.58,0],halfExtents:[50,.2,50],friction:.8,restitution:.03},
    {position:[0,-.16,0],halfExtents:[4.6,.16,4],friction:.7,restitution:.03},
  ]};
}
const vector=a=>({x:a[0],y:a[1],z:a[2]});
function wrap(body){
  if(!body?.position||!body.quaternion)throw Error('Each body needs position and quaternion arrays.');
  return {translation(){if(!body.position.every(Number.isFinite))throw Error('Non-finite body position.');return vector(body.position);},
    rotation(){if(!body.quaternion.every(Number.isFinite))throw Error('Non-finite body rotation.');const q=body.quaternion;return {x:q[0],y:q[1],z:q[2],w:q[3]};},
    linvel:()=>vector(body.velocity??[0,0,0]),isSleeping:()=>false,descriptor:body};
}
export function createSimulation(){
  const config=makeConfig(),initial=config.bodies.map(b=>({...b,position:[...b.position]})),kernel=factory(config);
  if(!Array.isArray(kernel?.bodies)||['step','addBody','removeBody'].some(name=>typeof kernel[name]!=='function'))throw Error('Kernel does not match SPEC.md.');
  const blocks=initial.map((b,index)=>{const current=kernel.bodies.find(x=>x.id===b.id);return {id:index,body:wrap(current),initial:vector(b.position),color:COLORS[Math.floor(index/3)]};});
  let time=0,shots=0;
  return {blocks,world:{removeRigidBody:body=>kernel.removeBody(body.descriptor.id)},get time(){return time;},get shots(){return shots;},
    step(){kernel.step(STEP);time+=STEP;},dispose(){kernel.dispose?.();},
    launch(target,power){const v=shotVelocity(target,power),id='ball-'+(++shots);
      const body=kernel.addBody({id,shape:'sphere',radius:.36,mass:9,position:[ORIGIN.x,ORIGIN.y,ORIGIN.z],quaternion:[0,0,0,1],velocity:[v.x,v.y,v.z],angularVelocity:[0,0,0],friction:.65,restitution:.22});
      return {id:shots,body:wrap(body),born:time};},
    knocked(){return blocks.filter(b=>{const p=b.body.translation(),q=b.body.rotation();return p.y<b.initial.y-.55||Math.hypot(p.x-b.initial.x,p.z-b.initial.z)>.95||1-2*(q.x*q.x+q.z*q.z)<.7;}).length;},
  };
}
export function shotVelocity(target,power){const flight=.74-Math.max(0,Math.min(1,power))*.43;return {x:(target.x-ORIGIN.x)/flight,y:(target.y-ORIGIN.y)/flight+4.905*flight,z:(target.z-ORIGIN.z)/flight};}

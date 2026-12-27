import * as THREE from 'three';
import {OrbitControls} from './vendor/OrbitControls.js';
import {RoundedBoxGeometry} from './vendor/RoundedBoxGeometry.js';
import {initializePhysics,createSimulation,shotVelocity,STEP,BLOCK,ORIGIN,COLORS} from './scene.mjs';

const $ = id => document.getElementById(id);
const viewport=$('viewport'), scene=new THREE.Scene(), camera=new THREE.PerspectiveCamera(36,1,.1,120);
const renderer=new THREE.WebGLRenderer({antialias:true,alpha:false});
renderer.setPixelRatio(Math.min(devicePixelRatio,2));
renderer.shadowMap.enabled=true; renderer.shadowMap.type=THREE.PCFSoftShadowMap;
renderer.toneMapping=THREE.ACESFilmicToneMapping; renderer.toneMappingExposure=1.16;
viewport.append(renderer.domElement);
scene.background=new THREE.Color('#f4f1ea'); scene.fog=new THREE.Fog('#f4f1ea',25,65);
scene.add(new THREE.HemisphereLight('#fffaf0','#b7bfaf',2.3));
const sun=new THREE.DirectionalLight('#fff7e5',3.8); sun.position.set(-5,11,7); sun.castShadow=true;
sun.shadow.mapSize.set(2048,2048); Object.assign(sun.shadow.camera,{left:-10,right:10,top:10,bottom:-10,near:1,far:35});
sun.shadow.bias=-.0002; sun.shadow.normalBias=.025; sun.shadow.radius=3; scene.add(sun);
const fill=new THREE.DirectionalLight('#e8f5ff',1.5);fill.position.set(7,6,-5);scene.add(fill);
const controls=new OrbitControls(camera,viewport); controls.target.set(0,1.6,0);
controls.enableDamping=true; controls.dampingFactor=.09; controls.enablePan=false;
controls.minDistance=9; controls.maxDistance=28; controls.minPolarAngle=.3; controls.maxPolarAngle=1.42;
controls.mouseButtons.LEFT=null; controls.mouseButtons.RIGHT=THREE.MOUSE.ROTATE;
controls.touches.ONE=null;controls.touches.TWO=THREE.TOUCH.DOLLY_ROTATE;
const matte=color=>new THREE.MeshStandardMaterial({color,roughness:.67,metalness:.02});
function mesh(geometry,material,x=0,y=0,z=0){const object=new THREE.Mesh(geometry,material);object.position.set(x,y,z);object.castShadow=true;object.receiveShadow=true;scene.add(object);return object;}
const floor=mesh(new THREE.PlaneGeometry(200,200),matte('#f1eee6'),0,-.382,0);floor.rotation.x=-Math.PI/2;floor.castShadow=false;
mesh(new RoundedBoxGeometry(9.2,.32,8,3,.12),matte('#e1e5d8'),0,-.16,0);
mesh(new RoundedBoxGeometry(9,.06,7.8,3,.03),matte('#d4dac9'),0,-.32,0);
const seam=new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(2.65,.002,2.65)),new THREE.LineBasicMaterial({color:'#bbc4b3',transparent:true,opacity:.55}));seam.position.y=.007;scene.add(seam);
const ballMaterial=new THREE.MeshPhysicalMaterial({color:'#313e39',roughness:.25,metalness:.24,clearcoat:.7,clearcoatRoughness:.3});
const ballGeometry=new THREE.SphereGeometry(.36,40,28);
const readyBall=mesh(ballGeometry,ballMaterial,ORIGIN.x,ORIGIN.y,ORIGIN.z);
const pad=mesh(new THREE.CylinderGeometry(.54,.57,.07,48),matte('#d8dece'),0,-.34,ORIGIN.z);
const launchRing=mesh(new THREE.TorusGeometry(.44,.009,8,64),new THREE.MeshBasicMaterial({color:'#acb69f'}),0,-.298,ORIGIN.z);launchRing.rotation.x=-Math.PI/2;
const dotGeometry=new THREE.SphereGeometry(.027,8,6), dotMaterial=new THREE.MeshBasicMaterial({color:'#75916c',transparent:true,opacity:.6});
const dots=Array.from({length:28},()=>{const dot=mesh(dotGeometry,dotMaterial);dot.castShadow=false;dot.visible=false;return dot;});
const blockGeometry=new RoundedBoxGeometry(BLOCK.x,BLOCK.y,BLOCK.z,3,BLOCK.radius);
const blockMaterials=COLORS.map(color=>new THREE.MeshPhysicalMaterial({color,roughness:.47,metalness:.01,clearcoat:.23,clearcoatRoughness:.55}));
const raycaster=new THREE.Raycaster(), pointer=new THREE.Vector2(), aimPlane=new THREE.Plane(new THREE.Vector3(0,0,1),0);
let sim,blocks=[],balls=[],slow=false,drag=null,hover=null,accumulator=0,previous=0,reloadAt=0,lastCount=-1,ready=false;
function failed(error){ready=false;cancelAim();$('loading').hidden=true;$('error').hidden=false;$('error').textContent='This submission stopped: '+error.message;console.error(error);}

function cameraHome(){camera.position.set(8.1,6.4,12.8);controls.target.set(0,1.65,0);if(innerWidth<700)camera.position.multiplyScalar(1.28);controls.update();}
function resize(){const w=viewport.clientWidth,h=viewport.clientHeight;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix();}
function sync(){
  for(const item of [...blocks,...balls]){item.mesh.position.copy(item.body.translation());item.mesh.quaternion.copy(item.body.rotation());}
  const count=sim.knocked();if(count!==lastCount){$('down').textContent=count;lastCount=count;}
  readyBall.visible=sim.time>=reloadAt;
  for(let i=balls.length-1;i>=0;i--){if(sim.time-balls[i].born>35||balls[i].body.translation().y < -15){scene.remove(balls[i].mesh);sim.world.removeRigidBody(balls[i].body);balls.splice(i,1);}}
}
function rebuild(){
  cancelAim();for(const item of [...blocks,...balls])scene.remove(item.mesh);sim?.dispose();sim=createSimulation();
  blocks=sim.blocks.map((item,index)=>({...item,mesh:mesh(blockGeometry,blockMaterials[Math.floor(index/3)])}));balls=[];
  reloadAt=0;accumulator=0;lastCount=-1;sync();$('shot-count').textContent='Ready when you are';$('hint').textContent='Click a block to shoot. Pull down for more power.';$('status').textContent='Tower rebuilt. 30 blocks standing.';
}
function shoot(target,power=.4){
  if(!ready||sim.time<reloadAt)return;
  const ball=sim.launch(target,power);balls.push({...ball,mesh:mesh(ballGeometry,ballMaterial)});reloadAt=sim.time+.75;
  $('shot-count').textContent=sim.shots+' shot'+(sim.shots===1?'':'s');$('hint').textContent='Aim again. Or rebuild for another go.';$('status').textContent='Shot '+sim.shots+' launched.';cancelAim();sync();
}
function aim(event){
  const bounds=viewport.getBoundingClientRect();pointer.set((event.clientX-bounds.left)/bounds.width*2-1,-(event.clientY-bounds.top)/bounds.height*2+1);raycaster.setFromCamera(pointer,camera);
  const hit=raycaster.intersectObjects(blocks.map(b=>b.mesh))[0];
  const point=hit?hit.point.clone():raycaster.ray.intersectPlane(aimPlane,new THREE.Vector3());
  if(!point||point.y<.1||point.y>6||Math.abs(point.x)>4)return null;
  return point;
}
function preview(target,power){
  const velocity=shotVelocity(target,power),end=(target.z-ORIGIN.z)/velocity.z;
  for(let i=0;i<dots.length;i++){const t=end*(i+1)/(dots.length+1);dots[i].position.set(ORIGIN.x+velocity.x*t,ORIGIN.y+velocity.y*t-4.905*t*t,ORIGIN.z+velocity.z*t);dots[i].visible=true;}
}
function reticle(event,power=0){$('reticle').hidden=false;$('reticle').style.left=event.clientX+'px';$('reticle').style.top=event.clientY+'px';$('charge-ring').style.strokeDashoffset=163.36*(1-power);}
function cancelAim(){drag=null;hover=null;dots.forEach(dot=>dot.visible=false);$('reticle').hidden=true;$('charge').hidden=true;}
viewport.addEventListener('pointerdown',event=>{
  if(event.button!==0||!ready||sim.time<reloadAt)return;const target=aim(event);if(!target)return;
  event.preventDefault();viewport.setPointerCapture(event.pointerId);drag={id:event.pointerId,startY:event.clientY,x:event.clientX,y:event.clientY,target,power:.4};
  reticle(event,.4);preview(target,.4);$('charge').hidden=false;charge(.4);
});
function charge(power){$('charge-fill').style.width=power*100+'%';$('charge-label').textContent=Math.round(power*100)+'%';$('charge-ring').style.strokeDashoffset=163.36*(1-power);}
viewport.addEventListener('pointermove',event=>{
  if(!ready)return;
  if(drag&&event.pointerId===drag.id){drag.power=THREE.MathUtils.clamp(.4+(event.clientY-drag.startY)/200,.08,1);charge(drag.power);preview(drag.target,drag.power);return;}
  if(event.buttons)return;
  hover=aim(event);if(!hover||sim.time<reloadAt){cancelAim();return;}reticle(event);preview(hover,.4);
});
viewport.addEventListener('pointerup',event=>{if(drag&&event.pointerId===drag.id){const {target,power}=drag;viewport.releasePointerCapture(event.pointerId);shoot(target,power);}});
viewport.addEventListener('pointercancel',cancelAim);viewport.addEventListener('lostpointercapture',cancelAim);viewport.addEventListener('pointerleave',()=>{if(!drag)cancelAim();});
viewport.addEventListener('contextmenu',event=>event.preventDefault());controls.addEventListener('start',()=>{if(!drag)cancelAim();});
function toggleSlow(){slow=!slow;$('slow').setAttribute('aria-pressed',String(slow));$('slow').querySelector('span').textContent=slow?'¼ speed':'Slow motion';}
$('reset').onclick=rebuild;$('slow').onclick=toggleSlow;$('demo').onclick=()=>shoot(new THREE.Vector3(.1,1.8,.8),.94);
document.addEventListener('keydown',event=>{if(/INPUT|TEXTAREA/.test(event.target.tagName))return;if(event.code==='Space'&&!event.repeat){event.preventDefault();toggleSlow();}if(event.key.toLowerCase()==='r'&&ready)rebuild();if(event.key==='Escape')cancelAim();});
document.addEventListener('visibilitychange',()=>{previous=performance.now();accumulator=0;cancelAim();});
window.addEventListener('resize',resize);
function tick(now){
  requestAnimationFrame(tick);const elapsed=Math.min((now-previous)/1000,.05);previous=now;
  if(ready&&!document.hidden){try{accumulator+=elapsed*(slow?.25:1);let steps=0;while(accumulator>=STEP&&steps++<8){sim.step();accumulator-=STEP;}sync();controls.update();renderer.render(scene,camera);}catch(error){failed(error);}}
}
try {
  await initializePhysics();cameraHome();resize();rebuild();ready=true;$('loading').hidden=true;previous=performance.now();requestAnimationFrame(tick);
  // Read-only state for checking this prototype; not an evaluation or score API.
  window.topple={snapshot:()=>({ready,shots:sim.shots,time:sim.time,slow,knocked:sim.knocked(),blocks:blocks.map(b=>({position:{...b.body.translation()},initial:{...b.initial},velocity:{...b.body.linvel()},sleeping:b.body.isSleeping()})),balls:balls.length}),
    targetScreen:()=>{const p=new THREE.Vector3(.1,1.8,.8).project(camera);return {x:(p.x+1)*innerWidth/2,y:(1-p.y)*innerHeight/2};}};
} catch(error){failed(error);}

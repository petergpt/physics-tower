import assert from 'node:assert/strict';
import {createSimulation} from './kernel.mjs';
import {makeConfig,shotVelocity,ORIGIN} from './scene.mjs';
const sim=createSimulation(makeConfig());
assert.equal(sim.bodies.length,30);for(const key of ['step','addBody','removeBody'])assert.equal(typeof sim[key],'function');
function finite(){for(const body of sim.bodies){assert.equal(body.position.length,3);assert.equal(body.quaternion.length,4);assert.ok([...body.position,...body.quaternion].every(Number.isFinite));}}
finite();for(let i=0;i<120;i++)sim.step(1/120);finite();
const v=shotVelocity({x:.1,y:1.8,z:.8},.94);
const ball=sim.addBody({id:'ball-test',shape:'sphere',radius:.36,mass:9,position:[ORIGIN.x,ORIGIN.y,ORIGIN.z],quaternion:[0,0,0,1],velocity:[v.x,v.y,v.z],angularVelocity:[0,0,0],friction:.65,restitution:.22});
assert.equal(ball.id,'ball-test');assert.ok(sim.bodies.includes(ball));
for(let i=0;i<120;i++)sim.step(1/120);finite();sim.removeBody('ball-test');assert.ok(!sim.bodies.some(b=>b.id==='ball-test'));sim.dispose?.();
console.log('Interface smoke complete. This is not a physics-quality test or score.');

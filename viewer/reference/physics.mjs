import RAPIER from './vendor/rapier.mjs';

export const STEP = 1 / 120;
export const BLOCK = Object.freeze({x:2.34, y:.5, z:.74, radius:.035});
export const ORIGIN = Object.freeze({x:0, y:1.05, z:6.2});
export const COLORS = ['#779e91','#a8bfa0','#d9b965','#d38b64','#c36c53','#759da6','#93b4b0','#bdb28f','#d8ad78','#bd765d'];
export async function initializePhysics() { await RAPIER.init(); }

export function createSimulation() {
  const world = new RAPIER.World({x:0,y:-9.81,z:0});
  world.timestep = STEP;
  world.integrationParameters.numSolverIterations = 12;
  world.integrationParameters.numInternalPgsIterations = 2;
  world.integrationParameters.maxCcdSubsteps = 4;
  world.createCollider(RAPIER.ColliderDesc.cuboid(50,.2,50).setTranslation(0,-.58,0).setFriction(.8));
  world.createCollider(RAPIER.ColliderDesc.cuboid(4.6,.16,4.0).setTranslation(0,-.16,0).setFriction(.7));
  const blocks = [], balls = [];
  for (let layer = 0; layer < 10; layer++) {
    for (let column = 0; column < 3; column++) {
      const cross = layer % 2 === 1, offset = (column - 1) * .79;
      const position = {x:cross ? offset : 0,y:BLOCK.y / 2 + layer * (BLOCK.y + .001),z:cross ? 0 : offset};
      const rotation = {x:0,y:cross ? Math.SQRT1_2 : 0,z:0,w:cross ? Math.SQRT1_2 : 1};
      const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(position.x,position.y,position.z)
        .setRotation(rotation).setLinearDamping(.08).setAngularDamping(.12).setCcdEnabled(true));
      world.createCollider(RAPIER.ColliderDesc.roundCuboid(BLOCK.x/2-BLOCK.radius,BLOCK.y/2-BLOCK.radius,BLOCK.z/2-BLOCK.radius,BLOCK.radius)
        .setDensity(1).setFriction(.52).setRestitution(.03),body);
      blocks.push({id:blocks.length,body,initial:position,color:COLORS[layer]});
    }
  }
  // Let contact constraints settle before showing the initial tower.
  for (let i=0;i<180;i++) world.step();
  for (const block of blocks) block.initial = {...block.body.translation()};
  let time = 0, shots = 0;
  function launch(target, power = .4) {
    const velocity = shotVelocity(target,power);
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(ORIGIN.x,ORIGIN.y,ORIGIN.z)
      .setLinvel(velocity.x,velocity.y,velocity.z).setCcdEnabled(true).setLinearDamping(.025).setAngularDamping(.22));
    world.createCollider(RAPIER.ColliderDesc.ball(.36).setMass(9).setRestitution(.22).setFriction(.65),body);
    const ball = {id:++shots,body,born:time}; balls.push(ball);
    return ball;
  }
  return {world,blocks,balls,launch,get time(){return time;},get shots(){return shots;},
    step(){world.step();time+=STEP;},
    dispose(){world.free();},
    knocked(){return blocks.filter(block=>{
      const p=block.body.translation(), q=block.body.rotation();
      const upright=1-2*(q.x*q.x+q.z*q.z);
      return p.y < block.initial.y-.55 || Math.hypot(p.x-block.initial.x,p.z-block.initial.z)>.95 || upright<.7;
    }).length;},
  };
}

export function shotVelocity(target, power) {
  const flight = .74 - Math.max(0,Math.min(1,power)) * .43;
  return {x:(target.x-ORIGIN.x)/flight,y:(target.y-ORIGIN.y)/flight+4.905*flight,z:(target.z-ORIGIN.z)/flight};
}

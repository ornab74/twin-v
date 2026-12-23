import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
const source=await readFile(new URL('../dist/engine/model.js',import.meta.url),'utf8');
const {Engine,geometryForStance,DEFAULT_CONFIG,stoppingDistance}=await import(`data:text/javascript;base64,${Buffer.from(source).toString('base64')}`);
const clear=()=>({valid:true,confidence:.95,age:0,range:Infinity,hazard:false,freeSpaceCertified:true,source:'synthetic-csi'});
function advance(e,seconds,observation=clear){for(let i=0;i<Math.round(seconds*120);i++){if(observation)e.setPerception(typeof observation==='function'?observation(e):observation);e.step(1/120);}}

test('missing perception and noncertifying CSI fail closed',()=>{
  const e=new Engine();advance(e,4,null);assert.equal(e.robot.x,0);assert.equal(e.status,'SENSOR_HOLD');
  advance(e,3,{valid:true,confidence:1,freeSpaceCertified:false,age:0,source:'strict-csi'});
  assert.equal(e.robot.x,0);assert.equal(e.status,'UNCERTAIN');
});
test('synthetic observability assumption permits movement after stable clear hold',()=>{
  const e=new Engine();advance(e,.9);assert.equal(e.robot.x,0);advance(e,4);
  assert.ok(e.robot.x>.6);assert.equal(e.status,'GUIDING');assert.equal(e.safety.sensorSource,'synthetic-csi');
});
test('estimated obstacle stops the footprint before contact',()=>{
  const e=new Engine(),obstacleX=4.5;
  advance(e,16,s=>({...clear(),hazard:true,range:obstacleX-s.robot.x-s.robot.frontExtent}));
  assert.ok(e.robot.v<.02);assert.ok(obstacleX-e.robot.x-e.robot.frontExtent>.45);
  assert.ok(['OBSTACLE_STOP','CLEARANCE_HOLD'].includes(e.status));assert.ok(e.metrics.stopCount>=1);
});
test('stale stream brakes and cannot silently resume',()=>{
  const e=new Engine();advance(e,4);assert.ok(e.robot.v>.2);const start=e.robot.x;advance(e,4,null);
  assert.equal(e.status,'SENSOR_HOLD');assert.ok(e.robot.v<.02);assert.ok(e.robot.x-start<1.2);
  const stopped=e.robot.x;advance(e,2,null);assert.equal(e.robot.x,stopped);
});
test('guide mode excludes hopping, bouncing and two-wheel study',()=>{
  const e=new Engine();assert.equal(e.command('hop'),false);assert.equal(e.command('bounce',true),false);
  assert.equal(e.command('twoWheel',true),false);assert.equal(e.robot.airborne,false);assert.equal(e.lab.phase,'idle');
});
test('geometry follows constant arms and rate-limited servo actuation',()=>{
  const high=geometryForStance(20),low=geometryForStance(55);assert.ok(high.height>low.height);assert.ok(high.width<low.width);
  const e=new Engine({scenario:'lab'});e.command('stance',55);const old=e.servos[0].angle;e.step(1/120);
  assert.ok(e.servos[0].angle-old<=DEFAULT_CONFIG.servoNoLoadSpeed/120);assert.ok(e.servos[0].angle<55);
  advance(e,3,null);assert.ok(Math.abs(e.robot.stance-55)<.1);
});
test('electrical model accounts for pack sag and consumed energy',()=>{
  const e=new Engine();advance(e,8);assert.ok(e.battery.loadedVoltage<e.battery.openCircuitVoltage);
  assert.ok(e.battery.energyWh>0);assert.ok(e.battery.ahUsed>0);assert.ok(e.battery.soc<.93);
  assert.ok(e.battery.servoPower>0);assert.ok(e.battery.current<=e.config.packCurrentLimit);
  assert.equal(e.servos.length,8);assert.equal(e.wheels.length,4);
});
test('independent wheel commands produce different currents',()=>{
  const e=new Engine({scenario:'lab'});e.command('drive',{wheelSpeeds:[3,0,2,0]});advance(e,.4,null);
  assert.notEqual(e.wheels[0].current,e.wheels[1].current);assert.notEqual(e.wheels[0].targetSpeed,e.wheels[2].targetSpeed);
  assert.ok(Math.abs(e.robot.omega)>.01);
});
test('fixed-step partitions produce identical lab state',()=>{
  const a=new Engine({scenario:'lab'}),b=new Engine({scenario:'lab'});a.command('drive',{v:.3,omega:.1});b.command('drive',{v:.3,omega:.1});
  for(let i=0;i<240;i++)a.step(1/120);for(let i=0;i<60;i++)b.step(1/30);
  assert.equal(a.robot.x,b.robot.x);assert.equal(a.robot.yaw,b.robot.yaw);assert.equal(a.battery.energyWh,b.battery.energyWh);
});
test('lab spring charges electrically, launches ballistically and lands',()=>{
  const e=new Engine({scenario:'lab'});assert.equal(e.command('hop',{energy:80}),true);let flew=false,chargeWh=0;
  for(let i=0;i<10*120;i++){e.step(1/120);flew||=e.robot.airborne;chargeWh+=e.battery.chargePower/120/3600;}
  assert.equal(flew,true);assert.equal(e.robot.airborne,false);assert.ok(e.lab.maxHeight>.10&&e.lab.maxHeight<.5);
  assert.ok(e.lab.landingForce>e.config.mass*e.config.gravity);assert.ok(chargeWh*3600>=80/e.config.springChargeEfficiency-.01);
  assert.equal(e.metrics.hopCount,1);assert.equal(e.lab.phase,'idle');
});
test('two-wheel study declares virtual support and rear two contacts',()=>{
  const e=new Engine({scenario:'lab'});assert.equal(e.command('twoWheel',true),true);advance(e,4,null);
  assert.equal(e.lab.virtualSupport,true);assert.equal(e.lab.contactWheels,2);assert.ok(e.robot.pitch>.4);
  assert.match(e.lab.assumption,/virtual support/);e.command('twoWheel',false);advance(e,4,null);
  assert.ok(Math.abs(e.robot.pitch)<.03);assert.equal(e.lab.contactWheels,4);
});
test('thermal fault and E-stop brake motion; reset remains gated',()=>{
  const e=new Engine();advance(e,4);e.command('estop');assert.equal(e.command('clearEstop'),false);
  advance(e,3);assert.equal(e.robot.v,0);assert.equal(e.status,'ESTOP');assert.equal(e.command('clearEstop'),true);
  e.command('fault',{type:'thermal',temperature:90});advance(e,.2);assert.equal(e.status,'THERMAL_HOLD');
});
test('braking envelope increases with speed and sensor delay',()=>{
  assert.ok(stoppingDistance(.8)>stoppingDistance(.4));
  assert.ok(stoppingDistance(.6,DEFAULT_CONFIG,.4)>stoppingDistance(.6,DEFAULT_CONFIG,.05));
});
test('invalid or infinite packet ages are never interpreted as fresh',()=>{
  const e=new Engine();advance(e,3,{...clear(),age:Infinity});
  assert.equal(e.robot.x,0);assert.equal(e.status,'SENSOR_HOLD');
});
test('directed hop partitions released spring energy and travels forward',()=>{
  const e=new Engine({scenario:'lab'});
  e.command('pose',{yaw:Math.PI/2});e.command('hop',{energy:120,launchAngleDeg:55});
  let launch;
  for(let i=0;i<8*120;i++){e.step(1/120);if(e.robot.airborne&&!launch)launch=e.snapshot();}
  assert.ok(launch);assert.equal(e.lab.launchAngleDeg,55);
  const energy=.5*e.config.mass*(launch.lab.horizontalTakeoffSpeed**2+launch.lab.verticalTakeoffSpeed**2);
  assert.ok(Math.abs(energy-launch.lab.releasedEnergy)<1e-9);
  assert.ok(e.lab.horizontalTravel>.35&&e.lab.horizontalTravel<1.1);
  assert.ok(e.robot.y>.35);assert.ok(Math.abs(e.robot.x)<1e-8);
  assert.equal(e.robot.airborne,false);
  assert.ok(e.lab.targetEnergy<=e.config.springMaxEnergy);
});
test('flight velocity keeps takeoff heading even if the chassis rotates',()=>{
  const e=new Engine({scenario:'lab'});e.command('hop',{energy:160,launchAngleDeg:45});
  while(!e.robot.airborne&&e.time<5)e.step(1/120);
  assert.equal(e.robot.airborne,true);
  assert.ok(e.robot.v>e.config.labSpeedLimit); // Do not clip launch energy to wheel cruise speed.
  e.robot.omega=.5; // An external yaw disturbance during the ballistic study.
  for(let i=0;i<15;i++)e.step(1/120);
  assert.ok(e.robot.yaw>.03);assert.ok(e.robot.x>.1);assert.ok(Math.abs(e.robot.y)<1e-9);
  assert.ok(e.wheels.every(w=>w.force===0));
});

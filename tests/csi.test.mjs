import test from 'node:test';
import assert from 'node:assert/strict';
import {createWorld,updateWorld,evaluateClearance,segmentIntersectsBox} from '../dist/engine/world.js';
import {synthesizeCSI,estimateCSI,CSISensor} from '../dist/engine/csi.js';
const robot={x:0,y:.6,z:.72,yaw:Math.PI/2,radius:.52};
const cleanConfig={seed:12,packetLoss:0,noiseStd:.002,multipath:.0005};

test('world is deterministic, with four anchors and a known-map route',()=>{
 const a=createWorld(),b=createWorld();updateWorld(a,10);updateWorld(b,10);
 assert.deepEqual(a,b);assert.equal(a.anchors.length,4);assert.equal(a.obstacles[0].x,0);assert.equal(a.route[0].y,0);
});
test('forward model yields deterministic complex 64-subcarrier samples',()=>{
 const world=createWorld('blocked');const a=synthesizeCSI({robot,world,config:cleanConfig}),b=synthesizeCSI({robot,world,config:cleanConfig});
 assert.deepEqual(a.channels[0].real,b.channels[0].real);assert.equal(a.channels[0].real.length,64);assert.ok(a.channels[0].imag.some(v=>Math.abs(v)>0));
});
test('location comes from channels, not object truth passed to estimator',()=>{
 const world=createWorld();updateWorld(world,10);const frame=synthesizeCSI({robot,world,config:cleanConfig,t:10});const first=estimateCSI(frame);
 world.obstacles[0].x=100;world.obstacles[0].y=100;const second=estimateCSI(frame);assert.deepEqual(first,second);
 assert.equal(first.diagnostics.groundTruthUsedByEstimator,false);assert.ok(first.estimatedObstacles.length>0);assert.ok(first.diagnostics.fitQuality>.5);
 assert.ok(Math.abs(first.estimatedObstacles[0].x)<1.5);assert.ok(Math.abs(first.estimatedObstacles[0].y-3.7)<1.5);assert.equal(first.hazard,true);
 assert.equal(first.nearestDistance,first.range);assert.equal(first.obstacleAhead,first.hazard);assert.equal(first.rangeReference,'center');
});
test('complete dropout and a single independent link invalidate sensing',()=>{
 const world=createWorld('clear');const missing=estimateCSI(synthesizeCSI({robot,world,config:{...cleanConfig,packetLoss:1}}));
 assert.equal(missing.valid,false);assert.equal(missing.links.filter(x=>x.received).length,0);assert.equal(missing.freeSpaceCertified,false);
 world.sensorFaults.activeAnchors=1;const single=estimateCSI(synthesizeCSI({robot,world,config:cleanConfig}));
 assert.equal(single.valid,false);assert.match(single.reason,/independent/);
});
test('strict CSI refuses to certify quiet channels as obstacle-free space',()=>{
 const frame=synthesizeCSI({robot,world:createWorld('clear'),config:cleanConfig});const o=estimateCSI(frame,{mode:'strict'});
 assert.equal(o.valid,false);assert.equal(o.freeSpaceCertified,false);assert.equal(o.safetyQualified,false);assert.match(o.reason,/cannot certify/);
});
test('weak target can be missed while independent evaluator reports a collision',()=>{
 const world=createWorld('weak');const o=estimateCSI(synthesizeCSI({robot,world,config:cleanConfig}));
 assert.equal(o.hazard,false);assert.equal(o.safetyQualified,false);
 const collision=evaluateClearance(world,{...robot,x:0,y:4.1});assert.equal(collision.collision,true);assert.equal(collision.source,'evaluation-only ground truth');
});
test('latency keeps initial output invalid before delivering delayed samples',()=>{
 const world=createWorld('clear'),sensor=new CSISensor({...cleanConfig,latency:.15});
 assert.equal(sensor.update({robot,world,t:0}).valid,false);assert.equal(sensor.update({robot,world,t:.1}).valid,false);
 const o=sensor.update({robot,world,t:.16});assert.equal(o.valid,true);assert.ok(o.age>=.15);assert.equal(o.assumedCoverage,true);
});
test('axis-aligned and crossing slab intersections work',()=>{
 const box={x:0,y:0,width:2,depth:2};assert.equal(segmentIntersectsBox({x:-2,y:0},{x:2,y:0},box),true);
 assert.equal(segmentIntersectsBox({x:2,y:-2},{x:2,y:2},box),false);
});
test('declared lateral motion bound marks a potential crossing from channel data',()=>{
 const world=createWorld('aisle');
 const frame=synthesizeCSI({robot:{...robot,y:0},world,config:cleanConfig,t:0});
 const instantaneous=estimateCSI(frame,{assumedMaxLateralSpeedMps:0});
 const bounded=estimateCSI(frame,{assumedMaxLateralSpeedMps:1.5,predictionHorizonSeconds:1});
 assert.equal(instantaneous.hazard,false);assert.equal(bounded.hazard,true);assert.equal(bounded.potentialCrossing,true);
 assert.equal(bounded.diagnostics.lateralMotionAllowanceM,1.5);
 assert.equal(bounded.diagnostics.groundTruthUsedByEstimator,false);
});

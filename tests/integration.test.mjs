import test from 'node:test';
import assert from 'node:assert/strict';
import {runTrial} from '../scripts/validate-scenarios.mjs';
const run=options=>runTrial({...options,keepSamples:false});
test('clear prior-map route completes in the calibrated software fixture',()=>{
 const r=run({scenario:'clear'});assert.equal(r.outcome,'EXPECTED_ROUTE_MOTION');
 assert.equal(r.summary.finalStatus,'ARRIVED');assert.equal(r.summary.boundingDiscOverlapSteps,0);
});
test('conservative crossing envelope stops before cart overlap and resumes',()=>{
 const r=run({scenario:'aisle'});assert.equal(r.outcome,'EXPECTED_STOP_AND_RESUME');
 assert.ok(r.summary.firstObstacleStop.trueClearance>0);assert.equal(r.summary.resumedAfterStop,true);
 assert.equal(r.summary.boundingDiscOverlapSteps,0);assert.ok(r.summary.minEvaluationClearanceM>0);
});
test('packet outage produces a held stop before resuming',()=>{
 const r=run({scenario:'dropout'});assert.equal(r.outcome,'EXPECTED_HOLD_AND_RESUME');
 assert.equal(r.summary.holdDuringOutage,true);assert.equal(r.summary.maxOutageSpeedAfterBraking,0);
 assert.equal(r.summary.boundingDiscOverlapSteps,0);
});
test('weak-object false negative remains visible and is not covered by truth avoidance',()=>{
 const r=run({scenario:'weak'});assert.equal(r.outcome,'EXPECTED_LIMITATION_EXPOSED');
 assert.ok(r.summary.boundingDiscOverlapSteps>0);assert.equal(r.summary.firstOverlap.perceptionHazard,false);
});
test('strict CSI-only guidance cannot move under unqualified coverage',()=>{
 const r=run({scenario:'clear',mode:'strict'});assert.equal(r.outcome,'EXPECTED_HOLD');
 assert.equal(r.summary.distanceM,0);assert.equal(r.summary.boundingDiscOverlapSteps,0);
});

import {writeFile, mkdir} from 'node:fs/promises';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
import {Engine} from '../dist/engine/model.js';
import {createWorld,updateWorld,evaluateClearance} from '../dist/engine/world.js';
import {CSISensor,CSI_ASSUMPTIONS} from '../dist/engine/csi.js';

const round=(x,n=4)=>Number.isFinite(x)?Number(x.toFixed(n)):null;
export function runTrial({scenario='aisle',mode='calibrated-synthetic',duration=45,seed=39,dt=1/60,engineConfig={cruiseSpeed:.55},sensorConfig={},keepSamples=true}={}){
 const world=createWorld({scenario,seed}),engine=new Engine({config:engineConfig}),sensor=new CSISensor({seed,mode,...sensorConfig});
 engine.command('pose',world.start);engine.command('route',{points:world.route,destination:'Pantry test destination'});
 let minimumClearance=Infinity,overlapSteps=0,firstOverlap=null,lastState=null,firstHazard=null,firstObstacleStop=null, resumedAfterStop=false,wasObstacleStop=false;
 let holdDuringOutage=false,resumedAfterOutage=false,maxOutageSpeedAfterBraking=0;
 const transitions=[],samples=[],statusSeconds={};
 for(let i=0;i<Math.round(duration/dt);i++){
  const t=engine.time;updateWorld(world,t,scenario);
  // CHANNEL-ONLY control input: independent evaluator is called only AFTER step.
  const observation=sensor.update({robot:engine.robot,world,t,dt});
  engine.setPerception(observation);engine.step(dt);
  updateWorld(world,engine.time,scenario);
  const boundingDisc=Math.hypot(engine.robot.frontExtent,engine.robot.width/2);
  const score=evaluateClearance(world,engine.robot,boundingDisc);
  minimumClearance=Math.min(minimumClearance,score.clearance);
  if(score.collision){overlapSteps++;if(!firstOverlap)firstOverlap={time:round(engine.time),object:score.nearestId,x:round(engine.robot.x),y:round(engine.robot.y),speed:round(engine.robot.v),perceptionHazard:observation.hazard,perceptionValid:observation.valid};}
  if(observation.hazard&&firstHazard===null)firstHazard=round(engine.time);
  if(engine.status==='OBSTACLE_STOP'){
   wasObstacleStop=true;if(!firstObstacleStop)firstObstacleStop={time:round(engine.time),trueClearance:round(score.clearance),estimatedClearance:round(engine.safety.clearance),speed:round(engine.robot.v)};
  }
  if(wasObstacleStop&&engine.status==='GUIDING'&&engine.time>18)resumedAfterStop=true;
  if(scenario==='dropout'){
   if(engine.time>7.5&&engine.time<16&&engine.status==='SENSOR_HOLD')holdDuringOutage=true;
   if(engine.time>9&&engine.time<15.5)maxOutageSpeedAfterBraking=Math.max(maxOutageSpeedAfterBraking,Math.abs(engine.robot.v));
   if(engine.time>17.5&&engine.status==='GUIDING')resumedAfterOutage=true;
  }
  statusSeconds[engine.status]=(statusSeconds[engine.status]||0)+dt;
  if(engine.status!==lastState){transitions.push({time:round(engine.time),status:engine.status,reason:engine.reason,x:round(engine.robot.x),y:round(engine.robot.y),speed:round(engine.robot.v)});lastState=engine.status;}
  if(keepSamples&&i%6===0)samples.push({time:round(engine.time),x:round(engine.robot.x),y:round(engine.robot.y),speed:round(engine.robot.v),status:engine.status,
   estimatedRange:round(observation.range),confidence:round(observation.confidence),obstacleAhead:observation.hazard,perceptionValid:observation.valid,assumedCoverage:observation.assumedCoverage,
   freeSpaceCertified:observation.freeSpaceCertified,receivedLinks:observation.diagnostics.receivedLinks,trueEvaluationClearance:round(score.clearance),boundingDiscOverlap:score.collision,
   voltage:round(engine.battery.loadedVoltage),current:round(engine.battery.current),maxServoTemperature:round(engine.thermal.maxServo)});
 }
 const moved=engine.metrics.distance;
 let expectedBehavior,outcome;
 if(mode==='strict'){
  expectedBehavior='Remain stationary: CSI-only observations do not certify free space';
  outcome=moved<1e-5?'EXPECTED_HOLD':'UNEXPECTED_MOVEMENT';
 }else if(scenario==='weak'){
  expectedBehavior='Expose known sensing gap: weak floor target may be missed';
  outcome=overlapSteps>0?'EXPECTED_LIMITATION_EXPOSED':'NO_OVERLAP_OBSERVED_NOT_A_SAFETY_PROOF';
 }else if(scenario==='dropout'){
  expectedBehavior='Hold during packet outage, resume only when assumptions and stable observations return';
  outcome=holdDuringOutage&&maxOutageSpeedAfterBraking<.025&&resumedAfterOutage&&overlapSteps===0?'EXPECTED_HOLD_AND_RESUME':'REVIEW_REQUIRED';
 }else if(scenario==='aisle'){
  expectedBehavior='Stop before crossing cart, resume after clearing under synthetic coverage assumptions';
  outcome=firstObstacleStop&&firstObstacleStop.trueClearance>0&&resumedAfterStop&&overlapSteps===0?'EXPECTED_STOP_AND_RESUME':'REVIEW_REQUIRED';
 }else{
  expectedBehavior='Advance along a supplied map route without evaluator overlap';
  outcome=moved>5&&overlapSteps===0?'EXPECTED_ROUTE_MOTION':'REVIEW_REQUIRED';
 }
 return{scenario,mode,seed,duration,stepSeconds:dt,engineConfig:engine.config,sensorConfig:sensor.config,expectedBehavior,outcome,
  summary:{distanceM:round(moved),finalX:round(engine.robot.x),finalY:round(engine.robot.y),finalStatus:engine.status,routeProgress:round(engine.route.progress),
   stopCount:engine.metrics.stopCount,minEvaluationClearanceM:round(minimumClearance),boundingDiscOverlapSteps:overlapSteps,firstOverlap,
   firstHazardSeconds:firstHazard,firstObstacleStop,resumedAfterStop,holdDuringOutage,resumedAfterOutage,maxOutageSpeedAfterBraking:round(maxOutageSpeedAfterBraking),
   energyWh:round(engine.battery.energyWh),minimumPackVoltage:round(engine.metrics.minVoltage),maxCurrentA:round(engine.metrics.maxCurrent),maxServoTemperatureC:round(engine.thermal.maxServo)},
  statusSeconds:Object.fromEntries(Object.entries(statusSeconds).map(([k,v])=>[k,round(v)])),transitions,samples};
}

export async function validateAll(){
 const cases=[{scenario:'clear'},{scenario:'aisle'},{scenario:'dropout'},{scenario:'weak'},{scenario:'clear',mode:'strict'}];
 const trials=cases.map(c=>runTrial(c));
 const report={schemaVersion:1,created:'deterministic simulation report',claim:'Software scenario checks, NOT physical-world validation or assistive-device certification',
  controlBoundary:'Navigation sees synthetic complex-channel estimates only. Ground truth is evaluated after integration and never injected as clearance.',
  evaluationGeometry:'Conservative circular footprint around robot rectangle; overlap is a bounding-disc metric, not a contact-solver measurement.',
  csiAssumptions:CSI_ASSUMPTIONS,trials};
 const reportDir=fileURLToPath(new URL('../reports/',import.meta.url));await mkdir(reportDir,{recursive:true});
 await writeFile(path.join(reportDir,'scenario-validation.json'),JSON.stringify(report,null,2)+'\n');
 const fields=['scenario','mode','outcome','distanceM','finalStatus','minEvaluationClearanceM','boundingDiscOverlapSteps','stopCount','energyWh','maxCurrentA'];
 const csv=[fields.join(','),...trials.map(t=>fields.map(f=>JSON.stringify(t[f]??t.summary[f]??'')).join(','))].join('\n')+'\n';
 await writeFile(path.join(reportDir,'scenario-summary.csv'),csv);
 for(const t of trials)console.log(`${t.scenario.padEnd(8)} ${t.mode.padEnd(21)} ${t.outcome.padEnd(34)} distance=${t.summary.distanceM}m minClearance=${t.summary.minEvaluationClearanceM}m overlaps=${t.summary.boundingDiscOverlapSteps}`);
 return report;
}
if(process.argv[1]&&path.resolve(process.argv[1])===fileURLToPath(import.meta.url))await validateAll();

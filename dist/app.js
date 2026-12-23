import {Engine,PROVENANCE} from './engine/model.js';
import {createWorld,updateWorld,evaluateClearance,WORLD_ASSUMPTIONS} from './engine/world.js';
import {CSISensor,CSI_ASSUMPTIONS} from './engine/csi.js';
import {planRoute} from './engine/planner.js';
import {View3D} from './view3d.js';
import {DemoRecorder} from './recording.js';
import {updateDashboard,drawTelemetry,logEvent,toast,downloadJSON,downloadCSV} from './dashboard.js';

const $=id=>document.getElementById(id);
const scenarioMap={aisle:'clear',cart:'aisle',crossing:'pedestrian',package:'blocked',dropout:'dropout',weak:'weak'};
const app={engine:new Engine({config:{cruiseSpeed:.55,defaultStance:35}}),world:null,sensor:null,view:null,perception:{},snapshot:null,running:true,rate:1,mode:'guide',scenario:'cart',episode:0,logSeen:0,rows:[],history:{current:[],voltage:[],openVoltage:[]},evaluation:{collisions:0,minGap:Infinity,clearance:Infinity,contact:false},lastStatus:'',recording:false};

function resetSim({mode=app.mode,scenario=app.scenario}={}){
 app.mode=mode;app.scenario=scenario;app.episode++;app.engine.command('setConfig',{packResistance:.085});app.engine.reset(mode==='lab'?'lab':'aisle');
 app.world=createWorld({scenario:mode==='lab'?'lab':scenarioMap[scenario]||scenario,seed:39});
 app.engine.command('pose',mode==='lab'?{x:0,y:0,yaw:Math.PI/2}:app.world.start);
 app.engine.command('speed',Number($('speed').value));app.engine.command('stance',Number($('stance').value));app.engine.command('battery',{soc:Number($('soc').value)/100});
 app.sensor=new CSISensor({seed:39,mode:$('sensorMode').value==='strict'?'strict':'calibrated-synthetic',noiseStd:Number($('noise').value),packetLoss:Number($('packetLoss').value)});
 app.perception=app.sensor.snapshot();app.logSeen=0;app.lastStatus='';app.evaluation={collisions:0,minGap:Infinity,clearance:Infinity,contact:false};
 app.history={current:[],voltage:[],openVoltage:[]};$('eventLog').replaceChildren();
 if(mode==='guide')loadRoute();app.running=true;app.engine.command('play');app.snapshot=app.engine.snapshot();
 $('guideControls').hidden=mode!=='guide';$('labControls').hidden=mode!=='lab';$('guideMode').classList.toggle('active',mode==='guide');$('labMode').classList.toggle('active',mode==='lab');
 $('sceneName').textContent=mode==='guide'?'Retail guidance trial':'Mobility research arena';$('sceneSubtitle').textContent=mode==='guide'?'Synthetic store · deterministic seed 39':'Lumped spring + virtual support dynamics';$('scenario').value=scenario;
 $('stopBtn').classList.remove('armed');$('stopBtn').innerHTML='<span>■</span> EMERGENCY STOP';$('playBtn').textContent='Pause simulation';
 updatePerceptionBadge();if(app.view)app.view.setLayers({follower:mode==='guide'});
 logEvent('info',mode==='guide'?'New guided trial. Map knowledge is supplied; CSI estimates drive obstacle stops.':'Unoccupied mobility lab. Hop/balance mechanisms are reduced-order models.',0);
}
function loadRoute(){const goal=app.world.goals.find(g=>g.id===$('goal').value)||app.world.goals[0];
 const route=planRoute({bounds:app.world.bounds,shelves:app.world.shelves},app.engine.robot,goal,{radius:.74});
 if(!route.ok){app.engine.command('autonomy',false);toast(route.reason);return;}
 app.world.route=route.points;app.engine.command('route',{points:route.points,destination:goal.label});app.engine.command('autonomy',true);
}
function updatePerceptionBadge(){const strict=$('sensorMode').value==='strict';$('perceptionBadge').textContent=app.mode==='lab'?'MOBILITY LAB · ASSUMED MECHANICS':strict?'STRICT CSI ONLY · FREE SPACE UNPROVEN':'SYNTHETIC CSI · ASSUMED COVERAGE';$('perceptionBadge').classList.toggle('strict',strict&&app.mode==='guide');$('sensorHelp').textContent=strict?'Quiet CSI cannot certify free space. This mode conservatively holds the guide.':'Controlled synthetic coverage is assumed. This does not establish safe real-world detection.';}
function setCamera(mode){app.view.setCamera(mode);document.querySelectorAll('[data-camera]').forEach(b=>b.classList.toggle('active',b.dataset.camera===mode));}
function setRate(rate){app.rate=rate;document.querySelectorAll('[data-rate]').forEach(b=>b.classList.toggle('active',Number(b.dataset.rate)===rate));}
function evaluate(){if(app.mode!=='guide')return;const r=app.engine.robot,metric=evaluateClearance(app.world,r,Math.hypot(r.width/2,r.length/2));app.evaluation.clearance=metric.clearance;app.evaluation.minGap=Math.min(app.evaluation.minGap,metric.clearance);if(metric.collision&&!app.evaluation.contact){app.evaluation.collisions++;logEvent('error','Ground-truth evaluator detected contact. This does not trigger the controller.',app.engine.time);}app.evaluation.contact=metric.collision;app.evaluation.nearestId=metric.nearestId;}
function telemetry(){const s=app.snapshot,p=app.perception,b=s.battery;app.history.current.push(b.current);app.history.voltage.push(b.voltage);app.history.openVoltage.push(b.openCircuitVoltage);for(const v of Object.values(app.history))if(v.length>240)v.shift();
 app.rows.push({episode:app.episode,mode:app.mode,scenario:app.scenario,time:s.time,status:s.status,x:s.robot.x,y:s.robot.y,z:s.robot.z,speed:s.robot.v,stance:s.robot.stance,voltage:b.voltage,current:b.current,power:b.power,energyWh:b.energyWh,confidence:p.confidence,estimatedRange:Number.isFinite(p.range)?p.range:null,sensorAge:Number.isFinite(p.age)?p.age:null,trueGap:app.evaluation.clearance,contacts:app.evaluation.collisions});if(app.rows.length>24000)app.rows.shift();
 for(const e of s.events||[]){const seq=e.id??e.sequence??0;if(seq>app.logSeen){logEvent(e.level||e.severity||'info',e.message||e.text||e.type,e.time);app.logSeen=seq;}}
 if(app.lastStatus!==s.status){if(!s.events?.length)logEvent(/STOP|HOLD|UNCERTAIN/.test(s.status)?'warn':'info',s.reason,s.time);if($('voice').checked&&'speechSynthesis'in window){speechSynthesis.cancel();const t=/STOP|HOLD|UNCERTAIN|BRAK/.test(s.status)?'Stop. '+s.reason:s.status==='GUIDING'?'Proceeding along the aisle.':s.status==='ARRIVED'?'Destination reached.':'';if(t)speechSynthesis.speak(new SpeechSynthesisUtterance(t));}app.lastStatus=s.status;}
 updateDashboard(app);drawTelemetry(app);
}
function demoStage(stage){setRate(1);app.running=true;app.engine.command('play');switch(stage){
 case 0:$('sensorMode').value='calibrated';$('packetLoss').value='.015';$('noise').value='.0035';$('goal').value=app.world.goals[0].id;resetSim({mode:'guide',scenario:'cart'});setCamera('follow');break;
 case 1:app.sensor.configure({packetLoss:1});logEvent('warn','Recording experiment: radio packet stream removed.',app.engine.time);break;
 case 2:app.sensor.configure({packetLoss:.015});logEvent('info','Recording experiment: synthetic radio stream restored.',app.engine.time);break;
 case 3:resetSim({mode:'lab'});setCamera('orbit');app.engine.command('stance',52);break;
 case 4:app.engine.command('stance',22);break;
 case 5:app.engine.command('stance',35);app.engine.command('twoWheel',true);break;
 case 6:app.engine.command('twoWheel',false);break;
 case 7:app.engine.command('hop',{energy:90});break;
 case 8:app.engine.command('hop',{energy:120,launchAngleDeg:55});break;
 case 9:app.engine.command('bounce',{energy:120,enabled:true});break;
 case 10:app.engine.command('drive',{v:.35,omega:.12});break;
 }}

function bind(){
 $('guideMode').onclick=()=>{resetSim({mode:'guide'});setCamera('follow');};$('labMode').onclick=()=>{resetSim({mode:'lab'});setCamera('orbit');};
 $('scenario').onchange=e=>resetSim({scenario:e.target.value,mode:'guide'});$('goal').onchange=()=>resetSim({mode:'guide'});
 $('sensorMode').onchange=()=>{app.sensor.setMode($('sensorMode').value==='strict'?'strict':'calibrated-synthetic');updatePerceptionBadge();logEvent('warn','Perception mode changed: '+$('sensorMode').selectedOptions[0].textContent,app.engine.time);};
 $('playBtn').onclick=()=>{app.running=!app.running;app.engine.command(app.running?'play':'pause');$('playBtn').textContent=app.running?'Pause simulation':'Run simulation';};$('resetBtn').onclick=()=>resetSim();
 $('stopBtn').onclick=()=>{if(app.engine.emergencyStop){if(app.engine.command('clearEstop')){$('stopBtn').classList.remove('armed');$('stopBtn').innerHTML='<span>■</span> EMERGENCY STOP';}}else{app.engine.command('estop');$('stopBtn').classList.add('armed');$('stopBtn').textContent='RESET LATCHED STOP';}};
 const sliders=[['speed','speedOut',v=>v.toFixed(2)+' m/s',v=>app.engine.command('speed',v)],['stance','stanceOut',v=>v+'°',v=>app.engine.command('stance',v)],['noise','noiseOut',v=>v.toFixed(4),v=>app.sensor.configure({noiseStd:v})],['packetLoss','lossOut',v=>Math.round(v*100)+'%',v=>app.sensor.configure({packetLoss:v})],['soc','socOut',v=>v+'%',v=>app.engine.command('battery',{soc:v/100})],['hopEnergy','hopEnergyOut',v=>v+' J',()=>{}]];
 for(const[id,out,format,apply]of sliders){$(id).oninput=()=>{const v=Number($(id).value);$(out).textContent=format(v);apply(v);};$(out).textContent=format(Number($(id).value));}
 $('brownoutBtn').onclick=()=>{app.engine.command('fault',{type:'brownout'});toast('Injected pack undervoltage/resistance fault. Reset to restore nominal parameters.');};
 $('twoWheelBtn').onclick=()=>app.engine.command('twoWheel');$('hopBtn').onclick=()=>app.engine.command('hop',{energy:Number($('hopEnergy').value)});$('forwardHopBtn').onclick=()=>app.engine.command('hop',{energy:Number($('hopEnergy').value),launchAngleDeg:55});$('bounceBtn').onclick=()=>app.engine.command('bounce',{energy:Number($('hopEnergy').value),enabled:true});$('settleBtn').onclick=()=>resetSim({mode:'lab'});
 document.querySelectorAll('[data-rate]').forEach(b=>b.onclick=()=>setRate(Number(b.dataset.rate)));document.querySelectorAll('[data-camera]').forEach(b=>b.onclick=()=>setCamera(b.dataset.camera));
 for(const[id,key]of[['showRF','rf'],['showEstimate','estimates'],['showTruth','truth']])$(id).onchange=()=>app.view.setLayers({[key]:$(id).checked});
 document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>{document.querySelectorAll('[data-tab]').forEach(a=>a.classList.toggle('active',a===b));for(const n of['channel','power','joints'])$(n+'Tab').hidden=n!==b.dataset.tab;drawTelemetry(app);});
 $('assumptionsBtn').onclick=()=>$('notesDialog').showModal();$('closeNotes').onclick=()=>$('notesDialog').close();$('notesDialog').onclick=e=>{if(e.target===$('notesDialog'))$('notesDialog').close();};$('exportBtn').onclick=()=>downloadCSV(app.rows,'twin-v-telemetry.csv');$('exportConfigBtn').onclick=()=>downloadJSON({config:app.engine.config,provenance:PROVENANCE,radio:app.sensor.config,csiAssumptions:CSI_ASSUMPTIONS,worldAssumptions:WORLD_ASSUMPTIONS},'twin-v-model-parameters.json');$('clearLogBtn').onclick=()=>$('eventLog').replaceChildren();
 $('recordBtn').onclick=async()=>{if(app.recorder.active){app.recorder.stop();return;}try{toast('Recording an 80-second live trial: guidance, radio loss, and mobility lab.');await app.recorder.start();$('recordingBadge').hidden=false;$('recordBtn').classList.add('is-recording');$('recordBtn').innerHTML='<span class="record-dot"></span> Stop recording';}catch(e){toast(e.message);}};
 const held=new Set();function driveKeys(){if(app.mode==='lab'&&!app.recorder.active)app.engine.command('drive',{v:(Number(held.has('w'))-Number(held.has('s')))*.45,omega:(Number(held.has('a'))-Number(held.has('d')))*.45});}window.addEventListener('keydown',e=>{if(/INPUT|SELECT|TEXTAREA/.test(e.target.tagName))return;const k=e.key.toLowerCase();if('wasd'.includes(k)&&k.length===1){held.add(k);driveKeys();}});window.addEventListener('keyup',e=>{held.delete(e.key.toLowerCase());driveKeys();});window.addEventListener('blur',()=>{held.clear();driveKeys();});
}

async function start(){
 $('noise').min='0';$('noise').max='.05';$('noise').step='.0005';$('noise').value='.0035';$('packetLoss').step='.005';$('packetLoss').value='.015';$('hopEnergy').max='160';
 app.world=createWorld();$('goal').replaceChildren(...app.world.goals.map(g=>{const o=document.createElement('option');o.value=g.id;o.textContent=g.label;return o;}));
 app.view=new View3D($('scene'),{camera:'follow',pixelRatio:1.25});app.view.setLayers({truth:false});$('loading').hidden=true;
 resetSim();setCamera('follow');
 app.recorder=new DemoRecorder({view:app.view,getState:()=>app,onStage:demoStage,onProgress:(t)=>{$('recordTime').textContent=Math.floor(t/60).toString().padStart(2,'0')+':'+Math.floor(t%60).toString().padStart(2,'0');},onFinish:({saved,bytes,manifest})=>{$('recordDataBtn').hidden=false;$('recordDataBtn').onclick=()=>downloadJSON(manifest,'twin-v-live-demo.json');$('recordingBadge').hidden=true;$('recordBtn').classList.remove('is-recording');$('recordBtn').innerHTML='<span class="record-dot"></span> Record demo';$('captureStatus').textContent='Recording complete · '+(bytes/1e6).toFixed(1)+' MB';toast(saved?'Live recording saved for delivery.':'Live recording downloaded to your device.');},onError:e=>toast('Recording: '+(e?.message||'capture error'))});
 bind();let last=performance.now(),acc=0,telemetryAt=-1,fpsAt=last,frames=0;
 function frame(now){const realDt=Math.min(.10,(now-last)/1000);last=now;frames++;if(app.running){acc+=realDt*app.rate;let count=0;while(acc>=1/60&&count++<12){updateWorld(app.world,app.engine.time,app.mode==='lab'?'lab':scenarioMap[app.scenario]||app.scenario);app.perception=app.sensor.update({robot:app.engine.robot,world:app.world,t:app.engine.time,dt:1/60});app.engine.setPerception(app.perception);app.engine.step(1/60);evaluate();acc-=1/60;}}
  app.snapshot=app.engine.snapshot();app.view.update(app.snapshot,app.world,app.perception,realDt);app.view.render();app.recorder.tick();
  if(now-telemetryAt>200){telemetryAt=now;telemetry();}if(now-fpsAt>1000){$('fps').textContent=Math.round(frames*1000/(now-fpsAt))+' fps';frames=0;fpsAt=now;}
  requestAnimationFrame(frame);
 }
 requestAnimationFrame(frame);$('statusText').textContent='Engine online · synthetic data';
}
window.addEventListener('error',e=>{console.error(e.error);toast('Simulation error: '+e.message);});
start().catch(e=>{console.error(e);$('loading').innerHTML='<div class="error-panel"><h2>Unable to initialize the simulator</h2><p></p></div>';$('loading').querySelector('p').textContent=e.message;});

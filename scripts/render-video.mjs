#!/usr/bin/env node
/**
 * OFFLINE ENGINE REPLAY: actual JS simulation states, not a browser recording.
 * npm install && node scripts/render-video.mjs --out ./outputs
 * Requires ffmpeg on PATH. No network, browser, RF hardware or motor control.
 */
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import {createHash} from 'node:crypto';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {createCanvas,GlobalFonts} from '@napi-rs/canvas';
import {Engine,PROVENANCE} from '../dist/engine/model.js';
import {createWorld,updateWorld,evaluateClearance,WORLD_ASSUMPTIONS} from '../dist/engine/world.js';
import {CSISensor,CSI_ASSUMPTIONS} from '../dist/engine/csi.js';
for(const f of ['/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf','/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf'])
 if(fs.existsSync(f)){GlobalFonts.registerFromPath(f,'Replay Sans');break;}
const args=process.argv.slice(2),arg=(k,d)=>{const i=args.indexOf(k);return i>=0?args[i+1]:d;};
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const out=path.resolve(arg('--out',path.join(root,'outputs')));
const FPS=Number(arg('--fps','24')),W=Number(arg('--width','1280')),H=Number(arg('--height','720'));
if(![24,30,60].includes(FPS)||W%2||H%2)throw new Error('FPS24/30/60 and even dimensions required.');
fs.mkdirSync(out,{recursive:true});
const base='twin-v-engine-replay',videoPath=path.join(out,base+'.mp4');
const tracePath=path.join(out,base+'-telemetry.json'),posterPath=path.join(out,base+'-poster.png');
const stages=[
 {id:'cart',name:'Cart crossing',duration:20,mode:'guide',scenario:'aisle',title:'Guided travel / autonomous hold',caption:'Synthetic CSI triggers braking. World truth is evaluated separately.'},
 {id:'radio',name:'Radio loss',duration:10,mode:'guide',scenario:'clear',title:'Radio loss / fail-closed behavior',caption:'Packets are removed, restored, then strict CSI mode is selected.'},
 {id:'stance',name:'Frame folding',duration:6,mode:'lab',scenario:'lab',title:'Twin inverted-V / changing stance',caption:'Live hinge states determine frame width and bridge height.'},
 {id:'balance',name:'Two-wheel',duration:7,mode:'lab',scenario:'lab',title:'Two-wheel study / VIRTUAL SUPPORT',caption:'Idealized support torque. This is not contact-resolved balance.'},
 {id:'vertical',name:'Vertical hop',duration:7,mode:'lab',scenario:'lab',title:'Vertical hop / assumed spring release',caption:'Stored-energy and ballistic equations; not a measured hardware jump.'},
 {id:'forward',name:'Forward hop',duration:7,mode:'lab',scenario:'lab',title:'Directed hop / assumed launch vector',caption:'55-degree launch assumption. No obstacle-clearance success claimed.'},
 {id:'bounce',name:'Rebound',duration:8,mode:'lab',scenario:'lab',title:'Rebound / assumed contact response',caption:'Configured restitution dissipates energy; structural contact is not solved.'},
 {id:'drive',name:'Wheel drives',duration:7,mode:'lab',scenario:'lab',title:'Independent electric wheel motors',caption:'Separate wheel commands generate individual current and yaw responses.'},
];
let start=0;for(const s of stages){s.start=start;start+=s.duration;s.end=start;}
const DURATION=start,frames=[],trace=[],summaries=[],fixedDt=1/120,finite=v=>Number.isFinite(v)?v:null;
console.log('Executing actual JS engine, world and CSI: 72 seconds / seed39 / 120 Hz.');
for(let si=0;si<stages.length;si++){
 const stage=stages[si],e=new Engine({config:{cruiseSpeed:.55,defaultStance:35},scenario:stage.mode==='lab'?'lab':'aisle'});
 const w=createWorld({scenario:stage.scenario,seed:39}),sensor=new CSISensor({seed:39,mode:'calibrated-synthetic',noiseStd:.0035,packetLoss:.015});
 e.command('pose',stage.mode==='lab'?{x:0,y:0,yaw:Math.PI/2}:w.start);
 if(stage.mode==='guide')e.command('route',{points:w.route,destination:'Pantry'});
 const done=new Set(),states=new Set();let p={},contact=false,contacts=0,minGap=Infinity,maxAir=0,maxI=0,minV=Infinity;
 const at=(k,t,c,v)=>{if(!done.has(k)&&e.time+1e-8>=t){done.add(k);e.command(c,v);}};
 for(let fi=0;fi<stage.duration*FPS;fi++){
  for(let k=0;k<120/FPS;k++){
   if(stage.id==='stance'){at('wide',0,'stance',53);at('narrow',3,'stance',20);}
   if(stage.id==='balance'){at('on',.2,'twoWheel',true);at('off',5.1,'twoWheel',false);}
   if(stage.id==='vertical')at('hop',.35,'hop',{energy:90});
   if(stage.id==='forward')at('hop',.35,'hop',{energy:120,launchAngleDeg:55});
   if(stage.id==='bounce')at('bounce',.35,'bounce',{energy:120,enabled:true});
   if(stage.id==='drive'){at('d1',.2,'drive',{wheelSpeeds:[2.2,4.1,2.8,4.5]});at('d2',3.7,'drive',{wheelSpeeds:[4.2,2.3,4.5,2.7]});at('stop',6,'drive',{wheelSpeeds:[0,0,0,0]});}
   updateWorld(w,e.time,stage.scenario);
   if(stage.id==='radio'){w.sensorFaults.packetLoss=e.time>=2&&e.time<6?1:0;if(e.time>=8)sensor.setMode('strict');}
   p=sensor.update({robot:e.robot,world:w,t:e.time,dt:fixedDt});e.setPerception(p);e.step(fixedDt);
  }
  const s=e.snapshot(),ev=stage.mode==='guide'?evaluateClearance(w,e.robot,Math.hypot(e.robot.width/2,e.robot.length/2)):{clearance:Infinity,collision:false};
  if(ev.collision&&!contact)contacts++;contact=ev.collision;minGap=Math.min(minGap,ev.clearance);
  maxAir=Math.max(maxAir,s.lab.lift||0);maxI=Math.max(maxI,s.battery.current);minV=Math.min(minV,s.battery.voltage);states.add(s.status);
  const f={time:stage.start+(fi+1)/FPS,stageIndex:si,stageTime:(fi+1)/FPS,snapshot:s,perception:structuredClone(p),
   obstacles:structuredClone(w.obstacles),shelves:w.shelves,evaluation:{clearance:finite(ev.clearance),contactCount:contacts,source:'Ground-truth evaluator only'}};
  frames.push(f);
  if(fi%Math.max(1,Math.round(FPS/6))===0||fi===stage.duration*FPS-1)trace.push({videoTime:f.time,episode:stage.id,episodeTime:s.time,
   status:s.status,reason:s.reason,robot:s.robot,servos:s.servos,wheels:s.wheels,battery:s.battery,lab:s.lab,safety:s.safety,
   perception:{valid:p.valid,confidence:p.confidence,range:finite(p.range),age:finite(p.age),mode:p.mode,reason:p.reason,
    freeSpaceCertified:p.freeSpaceCertified,diagnostics:p.diagnostics,spectra:p.spectra},evaluation:f.evaluation});
 }
 const s=e.snapshot();summaries.push({id:stage.id,duration:stage.duration,statuses:[...states],distance:s.metrics.distance,
  contactCount:contacts,minTrueClearance:finite(minGap),hopCount:s.metrics.hopCount,maxAirHeight:maxAir,maxCurrent:maxI,minVoltage:minV,events:s.events});
 console.log(stage.id+': '+[...states].join(', ')+'; hops='+s.metrics.hopCount+'; contacts='+contacts);
}
const hashes={};for(const name of ['model.js','world.js','csi.js'])hashes[name]=createHash('sha256').update(fs.readFileSync(path.join(root,'dist/engine',name))).digest('hex');
fs.writeFileSync(tracePath,JSON.stringify({title:'Twin V deterministic ENGINE REPLAY',recordingType:'Offline software rendering of JS simulation states. NOT a browser or hardware recording.',
 durationSeconds:DURATION,fps:FPS,width:W,height:H,seed:39,fixedDt,moduleSha256:hashes,stages,provenance:PROVENANCE,
 worldAssumptions:WORLD_ASSUMPTIONS,csiAssumptions:CSI_ASSUMPTIONS,config:frames[0].snapshot.config,summaries,telemetry:trace},null,2));
if(args.includes('--dry-run')){console.log(tracePath);process.exit(0);}

const canvas=createCanvas(W,H),ctx=canvas.getContext('2d'),SX=W/1280,SY=H/720;
const P={bg:'#07121f',panel:'#102334',line:'#274153',text:'#edf6fa',dim:'#94acbb',teal:'#43dbc6',amber:'#ffbc65',red:'#ff777a',blue:'#58a9fa'};
const scene={x:24,y:106,w:920,h:490},font=(s,b=false)=>(b?'bold ':'')+s+'px "Replay Sans",sans-serif';
const fmt=(v,d=2)=>Number.isFinite(v)?v.toFixed(d):'—',clock=t=>String(Math.floor(t/60)).padStart(2,'0')+':'+String(Math.floor(t%60)).padStart(2,'0');
function text(t,x,y,s=14,c=P.text,b=false,a='left'){ctx.font=font(s,b);ctx.fillStyle=c;ctx.textAlign=a;ctx.textBaseline='alphabetic';ctx.fillText(String(t),x,y);}
function round(x,y,w,h,r,c,stroke){ctx.beginPath();ctx.roundRect(x,y,w,h,r);ctx.fillStyle=c;ctx.fill();if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=1;ctx.stroke();}}
function wrap(t,x,y,max,size=11,color=P.dim){
 ctx.font=font(size);let line='',row=0;
 for(const word of String(t).split(' ')){if(ctx.measureText(line+word).width>max&&line){text(line.trim(),x,y+row*15,size,color);line='';if(++row===2)break;}line+=word+' ';}
 if(line&&row<2)text(line.trim(),x,y+row*15,size,color);
}
function shade(color,f){const c=color.replace('#','');return '#'+[0,2,4].map(i=>Math.max(0,Math.min(255,Math.round(parseInt(c.slice(i,i+2),16)*f))).toString(16).padStart(2,'0')).join('');}
let projection,faces,labels;
function project(p){const dx=p[0]-projection.x,dy=p[1]-projection.y,c=Math.cos(projection.a),s=Math.sin(projection.a);
 return[projection.ox+(dx*c-dy*s)*projection.scale,projection.oy-(dx*s+dy*c)*Math.sin(projection.e)*projection.scale-p[2]*Math.cos(projection.e)*projection.scale];}
const depth=p=>(p[0]-projection.x)*Math.sin(projection.a)+(p[1]-projection.y)*Math.cos(projection.a)-p[2]*Math.tan(projection.e);
function poly(points,fill,alpha=1,stroke='#344f60',bias=0){faces.push({points,fill,alpha,stroke,d:points.reduce((s,p)=>s+depth(p),0)/points.length+bias});}
function boxFrom(v,c,alpha=1){[[0,1,2,3],[4,7,6,5],[0,4,5,1],[1,5,6,2],[2,6,7,3],[3,7,4,0]].forEach((ids,i)=>poly(ids.map(j=>v[j]),shade(c,[.5,1.18,.82,.69,.91,1][i]),alpha));}
function box(x,y,z,w,d,h,c,alpha=1,T=p=>p){boxFrom([[-1,-1,0],[1,-1,0],[1,1,0],[-1,1,0],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]].map(([a,b,c])=>T([x+a*w/2,y+b*d/2,z+c*h])),c,alpha);}
function beam(a,b,w,t,c,f){
 const axis=b.map((v,i)=>v-a[i]),len=Math.hypot(...axis),q=axis.map(v=>v/Math.max(.001,len));
 let side=[q[1]*f[2]-q[2]*f[1],q[2]*f[0]-q[0]*f[2],q[0]*f[1]-q[1]*f[0]];
 const sl=Math.hypot(...side)||1;side=side.map(v=>v/sl);const v=[];
 for(const p of[a,b])for(const[u,k]of[[-1,-1],[1,-1],[1,1],[-1,1]])v.push(p.map((x,i)=>x+side[i]*u*w/2+f[i]*k*t/2));
 boxFrom(v,c);
}
function ring(x,y,rx,ry,yaw,color,alpha=.6){
 ctx.save();ctx.strokeStyle=color;ctx.globalAlpha=alpha;ctx.lineWidth=1.6;ctx.beginPath();
 for(let i=0;i<64;i++){const a=i/63*Math.PI*2,u=Math.cos(a)*rx,v=Math.sin(a)*ry,p=project([x+Math.sin(yaw)*u+Math.cos(yaw)*v,y-Math.cos(yaw)*u+Math.sin(yaw)*v,.016]);i?ctx.lineTo(...p):ctx.moveTo(...p);}
 ctx.closePath();ctx.stroke();ctx.restore();
}
function transform(r){return p=>{const[u0,v0,z0]=p,cp=Math.cos(r.pitch),sp=Math.sin(r.pitch),cr=Math.cos(r.roll),sr=Math.sin(r.roll);
 const v=v0*cp-z0*sp,z1=v0*sp+z0*cp,u=u0*cr-z1*sr,z=u0*sr+z1*cr;
 return[r.x+u*Math.sin(r.yaw)+v*Math.cos(r.yaw),r.y-u*Math.cos(r.yaw)+v*Math.sin(r.yaw),r.z+z];};}
function robot(frame){
 const s=frame.snapshot,r=s.robot,c=s.config,T=transform(r),f=[Math.cos(r.yaw),Math.sin(r.yaw),0],tire=c.tireRadius;
 box(0,0,-.025,.19,c.wheelbase+.15,.08,'#b5cddd',1,T);box(0,-.06,.055,.26,.44,.13,'#24475f',1,T);
 box(0,-.06,.185,.27,.45,.015,'#5e859d',1,T);
 for(let i=0;i<4;i++){
  const sign=i%2?1:-1,v=(i<2?1:-1)*c.wheelbase/2,top=[sign*c.hingeSpacing/2,v,-c.bridgeOffset],hub=[sign*r.track/2,v,tire-r.height];
  beam(T(top),T(hub),.060,.070,'#bed4e1',f);
  const a=[...top],b=[...hub];a[1]-=.06;b[1]-=.06;beam(T(a),T(b),.015,.025,'#577f99',f);
  box(top[0],v,-.03,.133,.071,.118,'#b6c8d3',1,T);box(top[0],v,.087,.15,.083,.016,'#227bd3',1,T);
  box(sign*.075,v+(i<2?.12:-.12),.002,.071,.133,.118,'#acbfcb',1,T);box(sign*.075,v+(i<2?.12:-.12),.12,.083,.15,.014,'#2b82d9',1,T);
  box(hub[0],v,hub[2]-.02,.075,.09,.13,'#7599b1',1,T);
  const ends=[];
  for(const side of[-1,1]){
   const face=[],disc=[];
   for(let j=0;j<28;j++){const a=j/28*Math.PI*2;
    face.push(T([hub[0]+side*c.tireWidth/2,v+Math.sin(a)*tire,hub[2]+Math.cos(a)*tire]));
    disc.push(T([hub[0]+side*(c.tireWidth/2+.002),v+Math.sin(a)*tire*.58,hub[2]+Math.cos(a)*tire*.58]));}
   poly(face,side*sign>0?'#233a49':'#172d3d',1,'#091a28');ends.push(face);poly(disc,'#97b5ca',1,'#466a83',-.001);
  }
  for(let j=0;j<28;j++)poly([ends[0][j],ends[0][(j+1)%28],ends[1][(j+1)%28],ends[1][j]],j%2?'#1b2d3b':'#263f50',1,'#142735');
  labels.push({type:'wheel',p:T([hub[0]+sign*(c.tireWidth/2+.006),v,hub[2]]),angle:s.wheels[i].angle,size:tire*projection.scale*.44});
  labels.push({type:'joint',p:T(top),size:5.5});box(hub[0]-sign*.075,v,hub[2]-.04,.08,.09,.08,'#3f6d8d',1,T);
 }
 beam(T([0,-.2,.18]),T([0,-.28,.44]),.026,.026,'#789bb2',f);box(0,-.28,.42,.18,.10,.05,'#284d69',1,T);
 for(const u of[-.06,.06])beam(T([u,-.28,.47]),T([u,-.28,.62]),.008,.008,'#acd3e6',f);
 for(const u of[-.18,.18])beam(T([u/2,-.4,.02]),T([u,-.78,.34]),.025,.025,'#8ba8bb',f);
 beam(T([-.18,-.78,.34]),T([.18,-.78,.34]),.035,.035,'#1b3449',[0,0,1]);
}
function world(frame){
 for(const s of frame.shelves){
  if(Math.abs(s.x-projection.x)>6)continue;
  const near=Math.max(s.y-s.depth/2,projection.y-1.2),far=Math.min(s.y+s.depth/2,projection.y+7.2);
  if(far<=near)continue;const d=far-near,y=(near+far)/2;
  box(s.x,y,.04,s.width,d,.16,'#36546b',.75);
  for(const level of[.4,.9,1.4,1.9])box(s.x,y,level,s.width,d,.04,'#7994a4',.6);
  for(const x of[s.x-s.width/2,s.x+s.width/2])for(const yy of[near,far])box(x,yy,.1,.04,.04,1.88,'#7a98aa',.65);
  const palette=['#427a88','#5276a6','#aa8d5e','#708c78'];
  for(let j=0;j<Math.floor(d/.45);j++)for(let l=0;l<3;l++)box(s.x,near+.22+j*.45,.44+l*.5,s.width*.7,.31,.31,palette[(j+l)%4],.72);
 }
 for(const o of frame.obstacles){
  if(o.type==='cart'){
   box(o.x,o.y,.12,o.width,o.depth,.06,'#71909e');box(o.x,o.y,.5,o.width,o.depth*.9,.5,'#c39b59',.75);
   for(const x of[o.x-o.width/2,o.x+o.width/2])for(const y of[o.y-o.depth/2,o.y+o.depth/2])box(x,y,.03,.1,.12,.13,'#1e3342');
   for(const x of[o.x-o.width/2,o.x+o.width/2])beam([x,o.y-o.depth/2,.17],[x,o.y-o.depth/2,1.04],.028,.028,'#b8c9cf',[0,1,0]);
   beam([o.x-o.width/2,o.y-o.depth/2-.14,1],[o.x+o.width/2,o.y-o.depth/2-.14,1],.035,.035,'#415767',[0,1,0]);
   labels.push({type:'caption',p:[o.x,o.y,1.16],text:'WORLD CART'});
  }else box(o.x,o.y,0,o.width,o.depth,o.height,'#b78e5c');
 }
}
function drawScene(frame,stage){
 ctx.save();ctx.beginPath();ctx.roundRect(scene.x,scene.y,scene.w,scene.h,15);ctx.clip();
 const grad=ctx.createLinearGradient(0,scene.y,0,scene.y+scene.h);grad.addColorStop(0,'#102437');grad.addColorStop(1,'#1a3547');
 ctx.fillStyle=grad;ctx.fillRect(scene.x,scene.y,scene.w,scene.h);
 const r=frame.snapshot.robot,lab=stage.mode==='lab';
 projection={x:lab?r.x*.25:r.x,y:lab?r.y*.25:r.y+.9,a:lab?.70:.55,e:.58,scale:lab?240:130,ox:475,oy:lab?462:414};
 ctx.lineWidth=.7;
 for(let i=-16;i<=20;i++){
  ctx.strokeStyle=i%2?'#274454':'#355263';
  for(const pts of[[[i*.5+projection.x,projection.y-8,0],[i*.5+projection.x,projection.y+10,0]],
   [[projection.x-8,i*.5+projection.y,0],[projection.x+8,i*.5+projection.y,0]]]){
   const a=project(pts[0]),b=project(pts[1]);ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();}
 }
 const sh=project([r.x,r.y,.01]);ctx.fillStyle='rgba(0,8,18,'+Math.max(.07,.27-frame.snapshot.lab.lift*.2)+')';
 ctx.beginPath();ctx.ellipse(sh[0],sh[1],(lab?110:68)*(1+frame.snapshot.lab.lift*.3),lab?35:22,-.1,0,Math.PI*2);ctx.fill();
 if(!lab){
  const d=frame.snapshot.safety.stoppingDistance,col=/STOP|BRAK|HOLD|UNCERTAIN/.test(frame.snapshot.status)?P.amber:P.teal;
  ring(r.x+Math.cos(r.yaw)*d/2,r.y+Math.sin(r.yaw)*d/2,r.width/2+.2,.7+d/2,r.yaw,col);
  const a=project([0,r.y-.6,0]),b=project([0,r.y+6,0]);ctx.setLineDash([8,8]);ctx.strokeStyle='#32b5ba';ctx.lineWidth=2;
  ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();ctx.setLineDash([]);
  for(const t of frame.perception.estimatedObstacles||[])ring(t.x,t.y,Math.max(.2,t.uncertainty||.3),Math.max(.2,t.uncertainty||.3),0,P.red,.7);
 }else ring(0,0,1.95,1.95,0,P.teal,.35);
 faces=[];labels=[];if(!lab)world(frame);robot(frame);faces.sort((a,b)=>b.d-a.d);
 for(const f of faces){ctx.globalAlpha=f.alpha;ctx.beginPath();f.points.map(project).forEach((p,i)=>i?ctx.lineTo(...p):ctx.moveTo(...p));
  ctx.closePath();ctx.fillStyle=f.fill;ctx.fill();ctx.strokeStyle=f.stroke;ctx.lineWidth=.7;ctx.stroke();}
 ctx.globalAlpha=1;
 for(const a of labels){
  const[x,y]=project(a.p);
  if(a.type==='caption'){round(x-57,y-15,114,23,5,'#182f43');text(a.text,x,y+1,11,P.amber,true,'center');}
  else{ctx.beginPath();ctx.arc(x,y,a.size,0,Math.PI*2);ctx.fillStyle=a.type==='wheel'?'#2876a7':'#5ca5dc';ctx.fill();
   ctx.strokeStyle='#c2dce9';ctx.lineWidth=1.1;ctx.stroke();
   if(a.type==='wheel')for(let k=0;k<4;k++){const ang=a.angle+k*Math.PI/2;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+Math.cos(ang)*a.size*.8,y+Math.sin(ang)*a.size*.8);ctx.stroke();}}
 }
 text(lab?'MOBILITY LAB':'SYNTHETIC RETAIL WORLD',43,135,14,P.dim,true);
 text('Isometric technical view • metres',43,155,12,'#7f9aab');
 if(!lab)text('World objects shown for evaluation; controller receives CSI observations only.',43,176,12,'#8faab9');
 round(40,527,888,54,9,'rgba(5,19,31,.91)');
 text(stage.title,55,550,17,stage.id==='balance'?P.amber:P.text,true);text(stage.caption,55,570,12,P.dim);
 if(frame.stageTime<1){round(352,208,248,44,10,'rgba(7,23,37,.92)','#3c6074');text('NEW SIMULATION EPISODE',476,236,14,P.teal,true,'center');}
 ctx.restore();ctx.strokeStyle=P.line;ctx.lineWidth=1;ctx.beginPath();ctx.roundRect(scene.x,scene.y,scene.w,scene.h,15);ctx.stroke();
}
function metric(x,y,title,value,unit,color=P.text){
 round(x,y,134,57,8,'#102537','#203e51');text(title.toUpperCase(),x+11,y+18,10.5,P.dim);
 text(value,x+11,y+44,23,color,true);text(unit,x+123,y+43,11.5,P.dim,false,'right');
}
function sidebar(frame,stage){
 const s=frame.snapshot,p=frame.perception,b=s.battery,col=/STOP|BRAK/.test(s.status)?P.red:/HOLD|UNCERTAIN/.test(s.status)?P.amber:P.teal;
 round(964,106,292,97,12,P.panel,P.line);text('CONTROLLER / MODEL STATE',978,127,11,P.dim,true);
 text(s.status.replaceAll('_',' '),978,154,18,col,true);wrap(s.reason,978,174,264,10.5);
 metric(964,215,'Ground speed',fmt(s.robot.v),'m/s');metric(1110,215,'Bridge height',fmt(s.robot.z),'m');
 metric(964,282,'Loaded bus',fmt(b.voltage,1),'V',P.blue);metric(1110,282,'Bus current',fmt(b.current,1),'A',P.amber);
 metric(964,349,'Stance angle',fmt(s.robot.stance,1),'deg');metric(1110,349,'Electrical power',fmt(b.power,0),'W');
 round(964,418,292,98,10,P.panel,P.line);text('INDEPENDENT WHEEL CURRENTS',978,438,11,P.dim,true);
 const colors=[P.teal,P.blue,P.amber,'#c79bff'];
 s.wheels.forEach((w,i)=>{const x=978+i*68;text(w.id,x,456,11,colors[i],true);round(x,465,54,8,4,'#253d4e');
  round(x,465,Math.max(2,Math.min(54,Math.abs(w.current)/12*54)),8,4,colors[i]);text(fmt(w.current,1)+' A',x,490,12);text(fmt(w.rpm,0)+' rpm',x,506,10,P.dim);});
 round(964,528,292,60,10,P.panel,P.line);text('8 SSPS-105 HINGE STATES',978,547,11,P.dim,true);
 s.servos.forEach((v,i)=>{const x=978+i*33;round(x,556,26,9,3,'#263f51');round(x,556,Math.max(1,Math.min(26,v.current/9*26)),9,3,v.overload?P.amber:P.blue);text(fmt(v.angle,0)+'°',x,580,9.5);});
 round(964,600,292,96,10,P.panel,P.line);
 if(stage.mode==='guide'){
  text('SYNTHETIC CSI / 64 SUBCARRIERS',978,620,11,P.dim,true);
  const a=p.spectra?.amplitude||[];
  if(a.length){const lo=Math.min(...a),hi=Math.max(...a);ctx.beginPath();ctx.strokeStyle=P.teal;ctx.lineWidth=1.5;
   a.forEach((v,i)=>{const x=978+i/Math.max(1,a.length-1)*263,y=653-(v-lo)/Math.max(.001,hi-lo)*22;i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.stroke();}
  text('Confidence '+fmt(p.confidence*100,0)+'%',978,677,12);
  text(p.mode==='strict'?'STRICT / HOLD':'ASSUMED COVERAGE',1242,677,10.5,P.amber,true,'right');
 }else{
  text('MOBILITY MODEL / LIVE VALUES',978,620,11,P.dim,true);
  text('Air height',978,643,11,P.dim);text(fmt(s.lab.lift)+' m',1242,643,14,P.teal,true,'right');
  text('Wheel contacts',978,663,11,P.dim);text(s.lab.contactWheels+' / 4',1242,663,14,P.text,true,'right');
  text(s.lab.virtualSupport?'VIRTUAL SUPPORT ACTIVE':'ASSUMED SPRING / CONTACT MODEL',978,684,10.5,P.amber,true);
 }
}
function draw(frame){
 ctx.save();ctx.scale(SX,SY);ctx.fillStyle=P.bg;ctx.fillRect(0,0,1280,720);
 const stage=stages[frame.stageIndex],s=frame.snapshot;
 text('TWIN V',26,43,29,P.text,true);text('DYNAMICS + GUIDANCE LAB',165,42,14,P.dim,true);
 text('8 servo hinge axes / 4 electric wheel motors / synthetic radio sensing',26,70,14,P.dim);
 round(871,22,166,29,7,'#123f44','#246c6a');text('ENGINE REPLAY',954,42,12.5,P.teal,true,'center');
 round(1048,22,208,29,7,'#3d3020','#6a5030');text('UNCALIBRATED MODEL',1152,42,12,P.amber,true,'center');
 text('OFFLINE RENDER • actual JS states • no browser or hardware recording',1256,73,11,P.dim,false,'right');
 drawScene(frame,stage);sidebar(frame,stage);
 text(clock(frame.time)+' / '+clock(DURATION),25,623,15,P.text,true);
 text('120 Hz integration • '+FPS+' fps replay • deterministic seed39',944,623,11.5,P.dim,false,'right');
 stages.forEach((st,i)=>{const x=25+st.start/DURATION*918,w=st.duration/DURATION*918-3,active=i===frame.stageIndex;
  round(x,637,w,8,3,i<frame.stageIndex?'#3f8c89':'#243a4b');if(active)round(x,637,Math.max(2,w*frame.stageTime/st.duration),8,3,P.teal);
  text(st.name,x+2,663,10.5,active?P.teal:P.dim,active);});
 text('Episode '+(frame.stageIndex+1)+' · model clock '+fmt(s.time,1)+' s',25,691,11.5,P.dim);
 const tag=stage.mode==='guide'?'TRUE CONTACTS: '+frame.evaluation.contactCount+' / evaluator only':'MOBILITY RESEARCH ONLY / no assisted user';
 text(tag,944,691,11,stage.mode==='guide'&&frame.evaluation.contactCount?P.red:P.amber,true,'right');
 ctx.restore();
}
draw(frames.find(f=>f.stageIndex===2&&f.stageTime>2.3)||frames[0]);
fs.writeFileSync(posterPath,canvas.toBuffer('image/png'));console.log('Poster ready: '+posterPath);
const encoder=spawn('ffmpeg',['-hide_banner','-loglevel','error','-y','-f','rawvideo','-pixel_format','rgba',
 '-video_size',W+'x'+H,'-framerate',String(FPS),'-i','pipe:0','-an','-c:v','libx264','-preset','veryfast',
 '-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',videoPath],{stdio:['pipe','ignore','pipe']});
let stderr='';encoder.stderr.on('data',data=>{stderr=(stderr+data).slice(-12000);});encoder.stdin.on('error',()=>{});
const completed=once(encoder,'close');
for(let i=0;i<frames.length;i++){
 draw(frames[i]);if(!encoder.stdin.write(canvas.data()))await once(encoder.stdin,'drain');
 if(i%(FPS*6)===0)console.log('Rendered '+fmt(i/FPS,0)+' / '+DURATION+' s');
}
encoder.stdin.end();const[code]=await completed;
if(code!==0)throw new Error('ffmpeg failed: '+stderr);
console.log(JSON.stringify({video:videoPath,telemetry:tracePath,poster:posterPath,duration:DURATION,frames:frames.length,bytes:fs.statSync(videoPath).size},null,2));

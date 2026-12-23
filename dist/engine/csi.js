import { segmentIntersectsBox } from './world.js';
/** Synthetic CSI research model, NOT a validated obstacle detector.
 * Forward model reads truth; exported estimator reads ONLY complex channels,
 * receiver pose and surveyed anchor locations. Exact empty-store/ego-motion
 * calibration is a strong simulation assumption, never real safety evidence.
 */
export const CSI_ASSUMPTIONS=Object.freeze({
  type:'Synthetic complex-channel + dictionary estimator; not RF ray tracing or real CSI hardware',
  calibration:'Ideal pose-conditioned empty-store baseline; surveyed anchor coordinates',
  targets:'Single-bounce point scatterers; simplified shelf attenuation; no material EM solver',
  observability:'Weak, static, low, occluded or multipath-confounded obstacles may be missed',
  safety:'Quiet CSI does not certify clear space. Confidence is a heuristic, not a probability.',
});
const C=299792458,TAU=Math.PI*2;
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const dist3=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y,(a.z||0)-(b.z||0));
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
function rngFrom(seed=39){let a=seed>>>0;return()=>{a+=0x6D2B79F5;let t=a;t=Math.imul(t^t>>>15,t|1);t^=t+Math.imul(t^t>>>7,t|61);return((t^t>>>14)>>>0)/4294967296;};}
function normal(rng){return Math.sqrt(-2*Math.log(Math.max(1e-9,rng())))*Math.cos(TAU*rng());}
const DEFAULTS={seed:39,mode:'calibrated-synthetic',subcarriers:64,carrierHz:5.18e9,
  bandwidthMHz:80,updateHz:5,latency:.12,staleAfter:.8,noiseStd:.0035,
  packetLoss:.015,multipath:.0015,searchRange:7.5,searchHalfWidth:3.6,gridStep:.4,
  assumedTargetHeight:.55,assumedTargetRadius:.45,
  assumedMaxLateralSpeedMps:1.5,predictionHorizonSeconds:1.0};
function receiverPose(robot){return{x:robot.x||0,y:robot.y||0,z:Math.max(.65,(robot.z||.7)+.25)};}
function attenuation(a,b,shelves){let hits=0;for(const s of shelves)if(segmentIntersectsBox(a,b,s))hits++;return Math.pow(.86,hits);}
function addPath(re,im,length,amplitude,offset,config){
  const n=re.length,df=config.bandwidthMHz*1e6/n;
  const p=-TAU*(config.carrierHz-config.bandwidthMHz*.5e6)*length/C+offset,d=-TAU*df*length/C;
  let cs=Math.cos(p),sn=Math.sin(p);const cd=Math.cos(d),sd=Math.sin(d);
  for(let k=0;k<n;k++){re[k]+=amplitude*cs;im[k]+=amplitude*sn;const next=cs*cd-sn*sd;sn=sn*cd+cs*sd;cs=next;}
}
/** Only this forward-model function reads scene objects. */
export function synthesizeCSI({robot,world,t=0,config={},random}){
  config={...DEFAULTS,...config};const rng=random||rngFrom(config.seed),n=config.subcarriers,receiver=receiverPose(robot);
  const faults=world.sensorFaults||{},totalDrop=clamp(config.packetLoss+(faults.packetLoss||0),0,1);
  const noiseStd=config.noiseStd+(faults.interference||0);
  const channels=world.anchors.map((anchor,index)=>{
    const received=index<(faults.activeAnchors??world.anchors.length)&&rng()>=totalDrop;
    const re=new Float64Array(n),im=new Float64Array(n),baselineRe=new Float64Array(n),baselineIm=new Float64Array(n);
    const direct=dist3(anchor,receiver),amp=2*attenuation(anchor,receiver,world.shelves)/(1+direct);
    addPath(baselineRe,baselineIm,direct,amp,.3*index,config);
    for(let j=0;j<world.shelves.length;j++){
      const s=world.shelves[j],p={x:s.x,y:s.y,z:s.height*.65},d1=dist3(anchor,p),d2=dist3(p,receiver);
      addPath(baselineRe,baselineIm,d1+d2,.07/Math.sqrt((1+d1)*(1+d2)),j*1.7,config);
    }
    re.set(baselineRe);im.set(baselineIm);
    if(received)for(const o of world.obstacles){
      const p={x:o.x,y:o.y,z:(o.z||0)+o.height/2},d1=dist3(anchor,p),d2=dist3(p,receiver);
      const targetAmp=.66*(o.reflectivity||0)*attenuation(anchor,p,world.shelves)*attenuation(p,receiver,world.shelves)/Math.sqrt((.4+d1)*(.4+d2));
      addPath(re,im,d1+d2,targetAmp,.65,config);
    }
    const residualRe=new Float64Array(n),residualIm=new Float64Array(n);let power=0;
    for(let k=0;k<n;k++)if(received){
      re[k]+=noiseStd*normal(rng)+config.multipath*Math.sin(t*.9+k*.31+index);
      im[k]+=noiseStd*normal(rng)+config.multipath*Math.cos(t*.7+k*.23+index);
      residualRe[k]=re[k]-baselineRe[k];residualIm[k]=im[k]-baselineIm[k];power+=re[k]**2+im[k]**2;
    }
    return{id:anchor.id,anchor:{...anchor},received,timestamp:t,real:re,imag:im,baselineRe,baselineIm,residualRe,residualIm,
      noisePower:2*noiseStd**2+config.multipath**2,rssi:received?-40+10*Math.log10(Math.max(1e-12,power/n)):-110};
  });
  return{timestamp:t,robot:{x:robot.x||0,y:robot.y||0,z:receiver.z,yaw:robot.yaw||0,radius:robot.radius||.52},
    channels,config:{...config},metadata:{synthetic:true,assumptions:CSI_ASSUMPTIONS}};
}
function correlation(channel,length,config){
  const re=channel.residualRe,im=channel.residualIm,n=re.length,df=config.bandwidthMHz*1e6/n;
  const phase=-TAU*config.bandwidthMHz*.5e6*length/C,delta=TAU*df*length/C;
  let cs=Math.cos(phase),sn=Math.sin(phase),r=0,i=0;const cd=Math.cos(delta),sd=Math.sin(delta);
  for(let k=0;k<n;k++){r+=re[k]*cs-im[k]*sn;i+=re[k]*sn+im[k]*cs;const next=cs*cd-sn*sd;sn=sn*cd+cs*sd;cs=next;}
  return(r*r+i*i)/Math.max(1e-16,channel.energy*n*n);
}
function aliases(o){
  o.nearestDistance=o.range;o.obstacleAhead=o.hazard;o.rangeReference='center';
  o.dropout=o.links.filter(l=>l.received).length<3;
  o.freeSpaceCertified=o.valid&&o.mode!=='strict';
  o.assumedCoverage=o.mode!=='strict';
  o.certificationBasis=o.freeSpaceCertified?'Synthetic observability assumption ONLY; not a safety certification':'None';
  o.source='synthetic CSI residual matched-filter estimator';
  return o;
}
/** Estimation boundary: no scene, obstacle list, labels or true clearance enter here. */
export function estimateCSI(frame,overrides={}){
  const config={...DEFAULTS,...frame.config,...overrides},available=frame.channels.filter(c=>c.received);
  for(const c of available){c.energy=c.residualRe.reduce((s,x,k)=>s+x*x+c.residualIm[k]**2,0)/c.residualRe.length;c.snr=Math.max(0,c.energy/Math.max(c.noisePower,1e-12)-1);}
  const first=available[0]||frame.channels[0];
  const spectra=first?{amplitude:Array.from(first.real,(x,i)=>Math.hypot(x,first.imag[i])),
    phase:Array.from(first.real,(x,i)=>Math.atan2(first.imag[i],x)),
    residual:Array.from(first.residualRe,(x,i)=>Math.hypot(x,first.residualIm[i])),
    subcarriers:Array.from(first.real,(_,i)=>i-first.real.length/2)}:{amplitude:[],phase:[],residual:[],subcarriers:[]};
  const links=frame.channels.map(c=>({id:c.id,received:c.received,rssi:c.rssi,residualEnergy:c.energy||0,snr:c.snr||0}));
  const base={timestamp:frame.timestamp,valid:false,confidence:0,hazard:false,range:Infinity,bearing:0,age:0,reason:'',estimatedObstacles:[],
    links,spectra,synthetic:true,safetyQualified:false,clearanceAssumed:config.mode!=='strict',mode:config.mode,
    diagnostics:{receivedLinks:available.length,requiredLinks:3,changeStatistic:available.reduce((s,c)=>s+c.snr,0)/Math.max(1,available.length),
      fitQuality:0,ambiguity:1,bandwidthMHz:config.bandwidthMHz,nominalDelayResolutionM:C/(config.bandwidthMHz*1e6),noisePower:first?.noisePower||0,groundTruthUsedByEstimator:false}};
  if(available.length<3){base.reason=available.length?'Insufficient independent CSI links':'CSI packets unavailable';base.confidence=available.length*.08;return aliases(base);}
  const active=available.filter(c=>c.snr>3);
  if(active.length<2){base.valid=config.mode!=='strict';base.confidence=config.mode==='strict'?.2:.87;
    base.reason=config.mode==='strict'?'Quiet CSI cannot certify clear space':'No resolvable channel anomaly · synthetic calibration';return aliases(base);}
  const {robot}=frame,forward={x:Math.cos(robot.yaw),y:Math.sin(robot.yaw)},lateral={x:-Math.sin(robot.yaw),y:Math.cos(robot.yaw)};
  let best=null;const cells=[],weightSum=active.reduce((s,c)=>s+Math.min(15,c.snr),0);
  for(let f=.35;f<=config.searchRange;f+=config.gridStep)for(let l=-config.searchHalfWidth;l<=config.searchHalfWidth+1e-6;l+=config.gridStep){
    const p={x:robot.x+forward.x*f+lateral.x*l,y:robot.y+forward.y*f+lateral.y*l,z:config.assumedTargetHeight},dRx=dist3(p,robot);let score=0;
    for(const c of active)score+=Math.min(15,c.snr)*correlation(c,dist3(c.anchor,p)+dRx,config);
    score/=Math.max(weightSum,1e-9);const cell={...p,forward:f,lateral:l,score};cells.push(cell);if(!best||score>best.score)best=cell;
  }
  const peak=clamp(best.score,0,1),nearby=cells.filter(c=>c.score>=best.score*.94);
  const variance=nearby.reduce((s,c)=>s+(c.x-best.x)**2+(c.y-best.y)**2,0)/Math.max(1,nearby.length);
  const uncertainty=clamp(Math.sqrt(variance)+C/(config.bandwidthMHz*1e6)*.22,.85,3.6),centerRange=Math.hypot(best.x-robot.x,best.y-robot.y);
  const bearing=wrap(Math.atan2(best.y-robot.y,best.x-robot.x)-robot.yaw);
  const confidence=clamp(peak*Math.min(1,active.length/3)*(1-uncertainty/8),0,.95);
  // Reachability envelope uses a declared motion bound, never world velocities.
  // A laterally approaching object can enter the path before a braking stop.
  const immediateHalfWidth=(robot.radius||.52)+config.assumedTargetRadius+uncertainty;
  const lateralReach=Math.max(0,config.assumedMaxLateralSpeedMps)*Math.max(0,config.predictionHorizonSeconds);
  const instantaneousCorridor=Math.abs(best.lateral)<=immediateHalfWidth;
  const corridor=Math.abs(best.lateral)<=immediateHalfWidth+lateralReach;
  const potentialCrossing=corridor&&!instantaneousCorridor;
  const hazard=corridor&&best.forward>0&&peak>.33;
  base.valid=peak>.33&&confidence>.24&&config.mode!=='strict';base.confidence=confidence;base.hazard=hazard;
  // This is a heuristic conservative range surrogate, NOT a proven lower bound.
  base.range=hazard?Math.max(0,best.forward-uncertainty-config.assumedTargetRadius):Infinity;base.bearing=bearing;
  base.potentialCrossing=potentialCrossing;
  base.estimatedObstacles=[{x:best.x,y:best.y,z:best.z,range:centerRange,bearing,uncertainty,confidence,source:'CSI residual matched filter',assumedRadius:config.assumedTargetRadius}];
  Object.assign(base.diagnostics,{lateralMotionAllowanceM:lateralReach,predictionHorizonSeconds:config.predictionHorizonSeconds,assumedMaxLateralSpeedMps:config.assumedMaxLateralSpeedMps,potentialCrossing,fitQuality:peak,ambiguity:clamp(uncertainty/3.6,0,1),activeLinks:active.length,gridCells:cells.length,uncertaintyM:uncertainty,
    topCells:cells.sort((a,b)=>b.score-a.score).slice(0,18).map(c=>({x:c.x,y:c.y,score:c.score}))});
  base.reason=config.mode==='strict'?'CSI-only occupancy is not safety-qualified':!base.valid?'Ambiguous channel inversion · hold':hazard?(potentialCrossing?'Potential crossing within assumed lateral-motion bound':'CSI anomaly in travel corridor'):'CSI anomaly outside reachable corridor';
  return aliases(base);
}
export class CSISensor{
  constructor(options={}){this.config={...DEFAULTS,...options};this.reset();}
  reset(options={}){this.config={...this.config,...options};this.random=rngFrom(this.config.seed);this.lastGenerated=-Infinity;this.pending=[];this.lastFrame=null;
    this.lastObservation=aliases({valid:false,confidence:0,hazard:false,range:Infinity,bearing:0,age:Infinity,reason:'CSI calibration pending',estimatedObstacles:[],links:[],
      spectra:{amplitude:[],phase:[],residual:[],subcarriers:[]},diagnostics:{receivedLinks:0,groundTruthUsedByEstimator:false},mode:this.config.mode,synthetic:true,safetyQualified:false});}
  configure(options={}){Object.assign(this.config,options);return this.config;}
  setMode(mode){this.config.mode=mode;}
  update({robot,world,t=0,dt=1/60}){
    if(t<this.lastGenerated)this.reset();
    if(t-this.lastGenerated>=1/this.config.updateHz-1e-8){const frame=synthesizeCSI({robot,world,t,config:this.config,random:this.random});this.lastFrame=frame;this.pending.push({readyAt:t+this.config.latency,frame});this.lastGenerated=t;}
    while(this.pending.length&&this.pending[0].readyAt<=t+1e-8){const{frame}=this.pending.shift();this.lastObservation=estimateCSI(frame,{mode:this.config.mode});}
    const o={...this.lastObservation,age:Math.max(0,t-(this.lastObservation.timestamp??-Infinity))};
    if(o.age>this.config.staleAfter){o.valid=false;o.reason='Stale CSI observations · hold';}
    o.mode=this.config.mode;if(o.mode==='strict')o.valid=false;return aliases(o);
  }
  snapshot(){return this.lastObservation;}
}

/** Deterministic reduced-order SI model. NOT a calibrated digital twin/hardware controller.
 * No world/obstacle imports: autonomy sees only setPerception(). x/y ground, z bridge
 * elevation; yaw=0 faces +x. Attitude radians; stance/servo angles degrees.
 * SSPS-105 references: https://www.tomo-ele.co.jp/tomoSSPS/product02.html
 * 12V, 37.3 Nm START/MAX (not continuous), 0.95s/90deg no-load, 9A listed max.
 * All other mechanical/electrical/thermal/contact constants are assumptions.
 */
export const PROVENANCE = Object.freeze({
  model:'Deterministic reduced-order SI model; not a calibrated digital twin',
  servoReference:'https://www.tomo-ele.co.jp/tomoSSPS/product02.html',
  specified:['SSPS-105 12 V variant','37.3 Nm listed start/max torque','9 A listed maximum current','0.95 s / 90 degrees listed no-load speed','0.780 kg including listed cable'],
  assumed:['mass/inertia','geometry','wheel motor constants','continuous design torque','battery equivalent circuit','thermal RC constants','traction/braking','hypothetical spring transmission','idealized two-wheel virtual support'],
  perception:'Injected observations only. Strict CSI cannot certify free space; movement requires explicit synthetic observability assumption.',
  propulsion:'Four independent electric wheel motors and eight SSPS-105 arm-positioning servos.',
  lab:'Lumped spring energy and ballistic flight. Two-wheel mode includes virtual support torque, not contact-resolved balance.',
  notModeled:['full rigid-body contact','tire slip identification','structural stress','Maxwell RF propagation','real CSI inversion accuracy','human handle forces','certified functional safety']
});
export const DEFAULT_CONFIG = Object.freeze({
  fixedDt:1/120,gravity:9.81,mass:20,wheelbase:1.12,armLength:.50,hingeSpacing:.16,tireRadius:.12,tireWidth:.10,bridgeOffset:.075,
  minStance:15,maxStance:60,defaultStance:38,servoCount:8,servoVoltage:12,servoMaxTorque:37.3,
  servoContinuousDesignTorque:6,servoNoLoadSpeed:90/.95,servoMaxCurrent:9,servoIdleCurrent:.06,
  servoWindingResistance:.82,servoThermalCapacity:95,servoThermalConductance:.65,servoAmbient:23,
  servoThermalWarning:65,servoThermalCutoff:82,servoMaxAngle:85,servoPositionGain:9,regulatorEfficiency:.90,
  wheelMotorKt:.68,wheelMotorKe:.68,wheelMotorResistance:1.30,wheelMotorMaxCurrent:12,wheelMotorSpeedGain:1.7,
  wheelMotorThermalCapacity:165,wheelMotorThermalConductance:1.4,maxWheelSpeed:14,wheelInertia:.024,
  rollingResistance:.018,maxAcceleration:.65,brakeDeceleration:.85,maxYawAcceleration:1.2,maxYawRate:.65,
  cruiseSpeed:.60,guideSpeedLimit:.80,labSpeedLimit:1.1,routeLookahead:.8,goalTolerance:.20,
  clearanceMargin:.70,controlLatency:.14,maxPerceptionAge:.65,minPerceptionConfidence:.60,resumeHoldSeconds:1.10,resumeHysteresis:.20,
  packNominalVoltage:24,packFullVoltage:28.8,packEmptyVoltage:21,packCapacityAh:12,packResistance:.085,packCurrentLimit:55,
  packBrownoutVoltage:20.5,packLowSoc:.05,electronicsPower:10,wheelThermalWarning:75,wheelThermalCutoff:95,
  springMaxEnergy:160,springDefaultEnergy:80,springChargePower:95,springChargeEfficiency:.70,springReleaseEfficiency:.58,
  springCrouchStance:55,landingContactTime:.11,bounceRestitution:.28,balanceTargetAngle:.67,balanceKp:7,balanceKd:4
});
const RAD=Math.PI/180;
const clamp=(x,a,b)=>Math.max(a,Math.min(b,Number.isFinite(x)?x:a));
const approach=(x,t,d)=>x+clamp(t-x,-d,d);
const wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
const copy=v=>typeof structuredClone==='function'?structuredClone(v):JSON.parse(JSON.stringify(v));
const LEGS=['FL','FR','RL','RR'];
export function geometryForStance(stance,c=DEFAULT_CONFIG){
  const a=clamp(stance,c.minStance,c.maxStance)*RAD;
  return {width:c.hingeSpacing+2*c.armLength*Math.sin(a)+c.tireWidth,track:c.hingeSpacing+2*c.armLength*Math.sin(a),height:c.tireRadius+c.armLength*Math.cos(a)+c.bridgeOffset,length:c.wheelbase+2*c.tireRadius,frontExtent:c.wheelbase/2+c.tireRadius};
}
export function stoppingDistance(v,c=DEFAULT_CONFIG,age=0){v=Math.abs(v);return v*v/(2*Math.max(.1,c.brakeDeceleration))+v*(c.controlLatency+Math.max(0,age))+c.clearanceMargin;}
export class Engine {
  constructor(options={}){this.config={...DEFAULT_CONFIG,...(options.config||options)};this.config.servoCount=8;this.reset(options.scenario||'aisle');}
  reset(scenario='aisle'){
    if(typeof scenario==='object')scenario=scenario.scenario||scenario.mode||'aisle';
    this.scenario=/lab|hop|balance|bounce/.test(String(scenario))?'lab':'aisle';this.mode=this.scenario==='lab'?'lab':'guide';
    this.time=0;this.accumulator=0;this.paused=false;this.autonomy=this.mode==='guide';this.emergencyStop=false;
    this.events=[];this.eventSequence=0;this.lastReason='';this.lastStatus='';this.clearTimer=0;this.perceptionAt=-Infinity;
    this.perception={valid:false,confidence:0,age:Infinity,nearestDistance:Infinity,obstacleAhead:false,freeSpaceCertified:false,source:'none',reason:'No observation received'};
    const c=this.config;
    this.robot={x:0,y:0,z:0,yaw:0,v:0,omega:0,roll:0,pitch:0,pitchRate:0,stance:c.defaultStance,targetStance:c.defaultStance,vx:0,vy:0,vz:0,airborne:false,...geometryForStance(c.defaultStance,c)};
    this.robot.z=this.robot.height;
    this.servos=LEGS.flatMap((leg,i)=>['splay','swing'].map((axis,j)=>({id:`${leg}_${axis}`,index:i*2+j,leg,axis,angle:j===0?c.defaultStance:0,target:j===0?c.defaultStance:0,velocity:0,current:c.servoIdleCurrent,temperature:c.servoAmbient,loadTorque:0,torque:0,voltage:c.servoVoltage,duty:0,overload:false,saturated:false,jammed:false,enabled:true,rotationSign:i%2===0?-1:1})));
    this.wheels=LEGS.map((leg,i)=>({id:leg,index:i,side:i%2===0?-1:1,command:0,targetSpeed:0,omega:0,rpm:0,angle:0,current:0,voltage:0,duty:0,torque:0,temperature:c.servoAmbient,force:0,normalLoad:c.mass*c.gravity/4,saturation:false,enabled:true}));
    this.battery={soc:.93,nominalVoltage:c.packNominalVoltage,capacityAh:c.packCapacityAh,voltage:0,loadedVoltage:0,openCircuitVoltage:0,current:0,power:0,totalPower:0,servoPower:0,drivePower:0,auxiliaryPower:c.electronicsPower,chargePower:0,ahUsed:0,energyWh:0,temperature:c.servoAmbient,brownout:false,limited:false,servoBusVoltage:c.servoVoltage};
    this.battery.openCircuitVoltage=this._openCircuitVoltage();this.battery.voltage=this.battery.loadedVoltage=this.battery.openCircuitVoltage;
    this.route={points:[{x:0,y:0},{x:8,y:0}],index:1,progress:0,completed:false,destination:'Aisle destination',distanceRemaining:8};
    this.manual={v:0,omega:0,wheels:null};
    this.lab={phase:'idle',timer:0,energy:0,targetEnergy:c.springDefaultEnergy,releasedEnergy:0,lift:0,verticalVelocity:0,maxHeight:0,contactWheels:4,landingForce:0,impactVelocity:0,chargePower:0,balanceEnabled:false,bounceEnabled:false,autoHop:false,virtualSupport:false,virtualSupportTorque:0,reboundCount:0,launchAngleDeg:90,takeoffSpeed:0,verticalTakeoffSpeed:0,horizontalTakeoffSpeed:0,takeoffYaw:0,takeoffX:0,takeoffY:0,horizontalTravel:0,assumption:'Lumped spring energy and ballistic motion. Contact impulses estimated, not solved.'};
    this.safety={stoppingDistance:c.clearanceMargin,clearance:Infinity,confidence:0,perceptionAge:Infinity,perceptionValid:false,freeSpaceCertified:false,hazard:false,blindStop:true,safeToProceed:false,sensorSource:'none',interlock:true,reason:'Waiting for an explicit usable perception observation'};
    this.thermal={maxServo:c.servoAmbient,maxWheel:c.servoAmbient,warning:false,cutoff:false,overloadedServos:0};
    this.metrics={distance:0,stopCount:0,hopCount:0,twoWheelSeconds:0,energyWh:0,maxSpeed:0,maxCurrent:0,minVoltage:this.battery.voltage,elapsed:0};
    this.status=this.mode==='guide'?'SENSOR_HOLD':'LAB_READY';this.reason=this.mode==='guide'?'Waiting for perception':'Mobility lab: abstract mechanisms, no guided user';
    this._event('reset',`Reset ${this.mode==='guide'?'aisle guidance':'mobility lab'} model`);return this.snapshot();
  }
  setPerception(observation={}){
    const range=Number.isFinite(observation.nearestDistance)?observation.nearestDistance:Number.isFinite(observation.range)?observation.range:Infinity;
    const centered=observation.rangeReference==='center'||observation.distanceReference==='center';
    const age=observation.age===undefined?0:Number.isFinite(observation.age)?Math.max(0,observation.age):Infinity;
    this.perception={...observation,valid:observation.valid===true,confidence:clamp(observation.confidence??0,0,1),age,nearestDistance:centered?Math.max(0,range-this.robot.frontExtent):range,obstacleAhead:observation.obstacleAhead===true||observation.hazard===true,freeSpaceCertified:observation.freeSpaceCertified===true,source:observation.source||'unspecified',reason:observation.reason||''};
    this.perceptionAt=this.time;return this;
  }
  command(name,payload){
    const o=typeof payload==='object'&&payload!==null?payload:{};
    switch(name){
      case 'play':case 'resume':this.paused=false;return true;
      case 'pause':this.paused=payload===undefined?true:Boolean(payload);return true;
      case 'reset':this.reset(payload||this.scenario);return true;
      case 'autonomy':this.autonomy=typeof payload==='boolean'?payload:o.enabled??true;this.manual.wheels=null;return true;
      case 'speed':this.config.cruiseSpeed=clamp(typeof payload==='number'?payload:o.value??o.speed,.05,this.config.guideSpeedLimit);return true;
      case 'stance':this.robot.targetStance=clamp(typeof payload==='number'?payload:o.value??o.angle,this.config.minStance,this.config.maxStance);return true;
      case 'servo':{const s=this.servos[o.index];if(!s)return false;if(Number.isFinite(o.target))s.manualTarget=clamp(o.target,-this.config.servoMaxAngle,this.config.servoMaxAngle);if(o.target===null)delete s.manualTarget;if('jammed'in o)s.jammed=Boolean(o.jammed);if('enabled'in o)s.enabled=Boolean(o.enabled);return true;}
      case 'route':{
        const points=Array.isArray(payload)?payload:o.points;if(!Array.isArray(points)||!points.length)return false;
        const p=points.map(p=>Array.isArray(p)?{x:Number(p[0]),y:Number(p[1])}:{x:Number(p.x),y:Number(p.y)}).filter(p=>Number.isFinite(p.x)&&Number.isFinite(p.y));if(!p.length)return false;
        this.route.points=p;this.route.index=Math.hypot(this.robot.x-p[0].x,this.robot.y-p[0].y)<this.config.goalTolerance?Math.min(1,p.length-1):0;this.route.completed=false;this.route.progress=0;this.route.destination=o.destination||'Aisle destination';this._updateRouteMetrics();this._event('route','Prior-map route loaded','info',{points:p.length});return true;
      }
      case 'pose':for(const k of ['x','y','yaw'])if(Number.isFinite(o[k]))this.robot[k]=o[k];this.robot.v=this.robot.omega=0;return true;
      case 'estop':this.emergencyStop=true;this.lab.autoHop=false;this.lab.balanceEnabled=false;this._event('estop','Emergency stop latched','error');return true;
      case 'clearEstop':if(Math.abs(this.robot.v)>.03||this.robot.airborne)return false;this.emergencyStop=false;this.clearTimer=0;this._event('estop-clear','Emergency stop reset; perception interlocks remain');return true;
      case 'mode':{
        const n=typeof payload==='string'?payload:o.mode;if(!['guide','aisle','lab','mobility'].includes(n))return false;
        this.mode=n==='lab'||n==='mobility'?'lab':'guide';this.scenario=this.mode==='lab'?'lab':'aisle';this.autonomy=this.mode==='guide';this.manual={v:0,omega:0,wheels:null};this.lab.balanceEnabled=false;this.lab.autoHop=false;this.lab.virtualSupport=false;if(!this.robot.airborne){this.lab.phase='idle';this.lab.energy=0;this.lab.lift=0;}this.clearTimer=0;this._event('mode',`Mode changed to ${this.mode}`);return true;
      }
      case 'drive':this.autonomy=false;this.manual.v=clamp(o.v??o.speed??0,-this.config.labSpeedLimit,this.config.labSpeedLimit);this.manual.omega=clamp(o.omega??o.turn??0,-this.config.maxYawRate,this.config.maxYawRate);this.manual.wheels=Array.isArray(o.wheelSpeeds)&&o.wheelSpeeds.length===4?o.wheelSpeeds.map(v=>clamp(v,-this.config.maxWheelSpeed,this.config.maxWheelSpeed)):null;return true;
      case 'wheel':if(!this.wheels[o.index])return false;this.autonomy=false;if(!this.manual.wheels)this.manual.wheels=[0,0,0,0];this.manual.wheels[o.index]=clamp(o.omega??o.speed??(o.throttle??0)*this.config.maxWheelSpeed,-this.config.maxWheelSpeed,this.config.maxWheelSpeed);return true;
      case 'hop':return this._requestHop(o);
      case 'twoWheel':case 'balance':{
        if(this.mode!=='lab'){this._event('interlock','Two-wheel mode disabled during assisted guidance','warning');return false;}if(this.robot.airborne||this.emergencyStop)return false;
        this.lab.balanceEnabled=typeof payload==='boolean'?payload:o.enabled??!this.lab.balanceEnabled;this.lab.virtualSupport=this.lab.balanceEnabled;this.lab.phase=this.lab.balanceEnabled?'balance':'recover';this.lab.timer=0;this.lab.assumption=this.lab.balanceEnabled?'Idealized attitude plant with virtual support torque; not a validated two-wheel balance controller.':PROVENANCE.lab;this._event('lab-balance',`Virtual-support two-wheel study ${this.lab.balanceEnabled?'enabled':'disabled'}`,'warning');return true;
      }
      case 'bounce':if(this.mode!=='lab'){this._event('interlock','Bounce experiments disabled during assisted guidance','warning');return false;}this.lab.bounceEnabled=typeof payload==='boolean'?payload:o.enabled??true;this.lab.autoHop=o.repeat===true;return this.lab.bounceEnabled&&this.lab.phase==='idle'?this._requestHop({...o,bounce:true}):true;
      case 'battery':if(Number.isFinite(o.soc))this.battery.soc=clamp(o.soc,0,1);if(Number.isFinite(o.capacityAh))this.config.packCapacityAh=clamp(o.capacityAh,.1,100);if(Number.isFinite(o.resistance))this.config.packResistance=clamp(o.resistance,.005,2);return true;
      case 'fault':if(o.type==='brownout'){this.battery.soc=.015;this.config.packResistance=.30;return true;}if(o.type==='servo-jam'){const s=this.servos[o.index??0];s.jammed=o.enabled??true;s.manualTarget=s.angle+20;return true;}if(o.type==='thermal'){this.servos[o.index??0].temperature=o.temperature??85;return true;}return false;
      case 'setConfig':case 'config':for(const[k,v]of Object.entries(o))if(k in DEFAULT_CONFIG&&Number.isFinite(v))this.config[k]=v;this.config.fixedDt=clamp(this.config.fixedDt,1/500,1/30);this.config.servoCount=8;this.config.brakeDeceleration=Math.max(.1,this.config.brakeDeceleration);this.config.packCapacityAh=Math.max(.1,this.config.packCapacityAh);return true;
      default:return false;
    }
  }
  step(dt=this.config.fixedDt){if(this.paused||!Number.isFinite(dt)||dt<=0)return this;this.accumulator+=Math.min(dt,5);const h=this.config.fixedDt;while(this.accumulator+1e-12>=h){this.accumulator-=h;this._stepFixed(h);}return this;}
  _stepFixed(dt){this.time+=dt;this._updateLab(dt);const demand=this._control(dt);this._updateServos(dt);this._updateDrive(dt,demand);this._updateElectrical(dt);this._updateAttitude(dt);this._updateRouteMetrics();this.metrics.elapsed=this.time;this.metrics.energyWh=this.battery.energyWh;this.metrics.maxSpeed=Math.max(this.metrics.maxSpeed,Math.abs(this.robot.v));this.metrics.maxCurrent=Math.max(this.metrics.maxCurrent,this.battery.current);this.metrics.minVoltage=Math.min(this.metrics.minVoltage,this.battery.voltage);}
  _control(dt){
    const c=this.config,p=this.perception,age=(p.age||0)+(this.time-this.perceptionAt),confidence=p.confidence||0,clearance=p.nearestDistance;
    const distance=stoppingDistance(this.robot.v,c,Number.isFinite(age)?age:c.maxPerceptionAge);
    this.safety={...this.safety,stoppingDistance:distance,clearance,confidence,perceptionAge:age,perceptionValid:p.valid&&age<=c.maxPerceptionAge,freeSpaceCertified:p.freeSpaceCertified,sensorSource:p.source,hazard:p.obstacleAhead,blindStop:false,safeToProceed:false};
    let reason='',holdStatus='';
    if(this.emergencyStop){reason='Emergency stop latched';holdStatus='ESTOP';}
    else if(this.battery.brownout||this.battery.soc<=c.packLowSoc){reason='Battery reserve / undervoltage interlock';holdStatus='POWER_HOLD';}
    else if(this.thermal.cutoff){reason='Actuator thermal cutoff';holdStatus='THERMAL_HOLD';}
    else if(this.mode==='guide'){
      if(!p.valid||p.dropout||age>c.maxPerceptionAge){reason=p.reason||(age>c.maxPerceptionAge?'Perception stream stale':'Perception unavailable');holdStatus='SENSOR_HOLD';this.safety.blindStop=true;}
      else if(!p.freeSpaceCertified){reason='CSI does not establish a certified obstacle-free corridor';holdStatus='UNCERTAIN';this.safety.blindStop=true;}
      else if(confidence<c.minPerceptionConfidence){reason='Sensing confidence below assumed demonstration threshold';holdStatus='UNCERTAIN';this.safety.blindStop=true;}
      else if(p.obstacleAhead&&(!Number.isFinite(clearance)||clearance<=distance+(this.safety.interlock?c.resumeHysteresis:0))){reason='Estimated obstacle inside braking / resume envelope';holdStatus='OBSTACLE_STOP';}
    }
    if(reason){this.clearTimer=0;this.safety.interlock=true;this.safety.reason=reason;const status=Math.abs(this.robot.v)>.02&&!['ESTOP','POWER_HOLD','THERMAL_HOLD'].includes(holdStatus)?'BRAKING':holdStatus;this._setStatus(status,reason);return {v:0,omega:0,hold:true,emergency:this.emergencyStop||this.battery.brownout||this.thermal.cutoff};}
    if(this.mode==='guide'){
      const resuming=this.safety.interlock||this.clearTimer<c.resumeHoldSeconds;
      const near=resuming&&p.obstacleAhead&&Number.isFinite(clearance)&&clearance<distance+c.resumeHysteresis;this.clearTimer=near?0:this.clearTimer+dt;
      if(this.clearTimer<c.resumeHoldSeconds){this.safety.interlock=true;this.safety.reason='Checking stable clear corridor before resuming';this._setStatus('CLEARANCE_HOLD',this.safety.reason);return {v:0,omega:0,hold:true};}
    }
    this.safety.interlock=false;this.safety.safeToProceed=true;this.safety.reason='';
    if(this.mode==='lab'&&this.lab.phase!=='idle'){this._setStatus(this.lab.phase==='balance'?'TWO_WHEEL_STUDY':`LAB_${this.lab.phase.toUpperCase()}`,this.lab.assumption);return {v:0,omega:0,hold:true,lab:true};}
    if(!this.autonomy){this._setStatus(this.mode==='lab'?'LAB_READY':'MANUAL',this.mode==='lab'?'Mobility research mode; no assisted user':'Manual drive with sensing interlocks');return {...this.manual,hold:false};}
    if(this.route.completed||!this.route.points.length){this._setStatus('ARRIVED','Destination reached; drive held');return {v:0,omega:0,hold:true};}
    let pnt=this.route.points[this.route.index],dx=pnt.x-this.robot.x,dy=pnt.y-this.robot.y,remaining=Math.hypot(dx,dy);
    if(remaining<c.goalTolerance){if(this.route.index<this.route.points.length-1){this.route.index++;pnt=this.route.points[this.route.index];dx=pnt.x-this.robot.x;dy=pnt.y-this.robot.y;remaining=Math.hypot(dx,dy);}else{this.route.completed=true;this._event('arrived',`Arrived at ${this.route.destination}`,'success');this._setStatus('ARRIVED','Destination reached; drive held');return {v:0,omega:0,hold:true};}}
    const heading=wrap(Math.atan2(dy,dx)-this.robot.yaw),omega=clamp(heading*1.65,-c.maxYawRate,c.maxYawRate);
    let v=Math.min(c.cruiseSpeed,c.guideSpeedLimit)*Math.max(0,Math.cos(heading))**3;if(Math.abs(heading)>.85)v=0;
    if(this.route.index===this.route.points.length-1)v=Math.min(v,Math.sqrt(Math.max(0,2*c.brakeDeceleration*(remaining-c.goalTolerance*.6))));
    if(p.obstacleAhead&&Number.isFinite(clearance)){const d=Math.max(0,clearance-c.clearanceMargin),latency=c.controlLatency+Math.max(0,age),a=c.brakeDeceleration;v=Math.min(v,Math.max(0,-a*latency+Math.sqrt(a*a*latency*latency+2*a*d)));}
    this._setStatus(Math.abs(heading)>.85?'TURNING':'GUIDING','Following a supplied prior-map route under synthetic sensing assumptions');return {v,omega,hold:false};
  }
  _updateServos(dt) {
    const c=this.config,r=this.robot;
    const contactScale=r.airborne?.08:this.lab.balanceEnabled?1.35:1;
    for(const s of this.servos){
      const swing=this.lab.balanceEnabled?(s.index<4?-12:8):0;
      s.target=Number.isFinite(s.manualTarget)?s.manualTarget:s.axis==='splay'?r.targetStance:swing;
      s.target=clamp(s.target,-c.servoMaxAngle,c.servoMaxAngle);
      const gravityTorque=c.mass*c.gravity/4*c.armLength*Math.sin(r.stance*RAD);
      const staticTorque=s.axis==='splay'?gravityTorque:c.mass*c.gravity/4*c.armLength*Math.abs(Math.sin(s.angle*RAD))*.5;
      s.loadTorque=staticTorque*contactScale;
      if(this.lab.phase==='load'&&s.axis==='splay')s.loadTorque+=6*this.lab.energy/Math.max(1,this.lab.targetEnergy);
      const derate=clamp((c.servoThermalCutoff-s.temperature)/Math.max(1,c.servoThermalCutoff-c.servoThermalWarning),0,1);
      const availableTorque=c.servoMaxTorque*derate*clamp(this.battery.servoBusVoltage/c.servoVoltage,0,1);
      const error=s.target-s.angle,loadFraction=clamp(s.loadTorque/Math.max(.1,availableTorque),0,1);
      const speed=c.servoNoLoadSpeed*Math.max(.06,1-.8*loadFraction)*derate;
      s.velocity=s.enabled&&!s.jammed&&!this.emergencyStop?clamp(error*c.servoPositionGain,-speed,speed):0;
      if(Math.abs(error)<=Math.abs(s.velocity*dt)){s.angle=s.target;s.velocity=0;}else s.angle+=s.velocity*dt;
      const dynamicTorque=Math.min(c.servoMaxTorque*.30,Math.abs(s.velocity)/c.servoNoLoadSpeed*c.servoMaxTorque*.15);
      s.torque=Math.min(availableTorque,s.loadTorque+dynamicTorque);
      const stall=s.jammed&&Math.abs(error)>.1?c.servoMaxCurrent:0;
      s.current=s.enabled?clamp(Math.max(stall,c.servoIdleCurrent+c.servoMaxCurrent*s.torque/c.servoMaxTorque+Math.abs(s.velocity)/c.servoNoLoadSpeed*.8),0,c.servoMaxCurrent):0;
      if(this.thermal.cutoff||this.battery.brownout)s.current=Math.min(s.current,.1);
      s.voltage=this.battery.servoBusVoltage;s.duty=clamp(s.current/c.servoMaxCurrent,0,1);
      s.overload=s.loadTorque>c.servoContinuousDesignTorque;s.saturated=s.loadTorque>=availableTorque||s.jammed;
      s.temperature+=(s.current*s.current*c.servoWindingResistance-c.servoThermalConductance*(s.temperature-c.servoAmbient))/c.servoThermalCapacity*dt;
    }
    const splay=this.servos.filter(s=>s.axis==='splay');r.stance=splay.reduce((sum,s)=>sum+s.angle,0)/splay.length;
    Object.assign(r,geometryForStance(r.stance,c));r.z=r.height+this.lab.lift;
    this.thermal.maxServo=Math.max(...this.servos.map(s=>s.temperature));this.thermal.overloadedServos=this.servos.filter(s=>s.overload).length;
  }
  _updateDrive(dt,demand){
    const c=this.config,r=this.robot;let totalForce=0,yawTorque=0;
    const track=r.track,bus=Math.max(0,this.battery.voltage);
    const targetV=clamp(demand.v||0,-c.labSpeedLimit,this.mode==='guide'?c.guideSpeedLimit:c.labSpeedLimit);
    const targetW=clamp(demand.omega||0,-c.maxYawRate,c.maxYawRate);
    for(const w of this.wheels){
      const target=demand.wheels?demand.wheels[w.index]:(targetV+w.side*targetW*track/2)/c.tireRadius;
      w.targetSpeed=clamp(target,-c.maxWheelSpeed,c.maxWheelSpeed);w.command=w.targetSpeed/c.maxWheelSpeed;
      const contact=!r.airborne&&(!this.lab.balanceEnabled||w.index>=2);
      w.normalLoad=contact?c.mass*c.gravity/(this.lab.balanceEnabled?2:4):0;
      if(contact)w.omega=(r.v+w.side*r.omega*track/2)/c.tireRadius;
      let requested=c.wheelMotorKe*w.targetSpeed+c.wheelMotorSpeedGain*(w.targetSpeed-w.omega);
      if(demand.emergency||this.battery.brownout||this.thermal.cutoff||!w.enabled)requested=0;
      w.voltage=clamp(requested,-bus,bus);w.duty=bus>.1?w.voltage/bus:0;
      const rawCurrent=(w.voltage-c.wheelMotorKe*w.omega)/c.wheelMotorResistance;
      w.current=clamp(rawCurrent,-c.wheelMotorMaxCurrent,c.wheelMotorMaxCurrent);w.saturation=Math.abs(rawCurrent)>=c.wheelMotorMaxCurrent||Math.abs(requested)>bus;
      w.torque=w.current*c.wheelMotorKt;
      if(this.lab.balanceEnabled&&w.index>=2)w.current=clamp(w.current+Math.abs(this.lab.virtualSupportTorque)/(2*c.wheelMotorKt)*.15,-c.wheelMotorMaxCurrent,c.wheelMotorMaxCurrent);
      w.force=contact?w.torque/c.tireRadius:0;
      if(contact){totalForce+=w.force;yawTorque+=w.force*w.side*track/2;}else w.omega+=(w.torque-.025*w.omega)/c.wheelInertia*dt;
      w.omega=clamp(w.omega,-c.maxWheelSpeed*1.25,c.maxWheelSpeed*1.25);w.angle+=w.omega*dt;w.rpm=w.omega*60/(2*Math.PI);
      w.temperature+=(w.current*w.current*c.wheelMotorResistance-c.wheelMotorThermalConductance*(w.temperature-c.servoAmbient))/c.wheelMotorThermalCapacity*dt;
    }
    const oldV=r.v;
    if(demand.emergency&&!r.airborne){r.v=approach(r.v,0,c.brakeDeceleration*dt);r.omega=approach(r.omega,0,c.maxYawAcceleration*dt);}
    else if(!r.airborne){
      const rolling=c.rollingResistance*c.mass*c.gravity;
      if(Math.abs(r.v)<.005&&Math.abs(totalForce)<=rolling){r.v=0;totalForce=0;}else totalForce-=rolling*Math.sign(r.v||totalForce);
      r.v+=clamp(totalForce/c.mass,-c.brakeDeceleration,c.maxAcceleration)*dt;
      if(demand.hold&&oldV*r.v<0)r.v=0;if(demand.hold&&Math.abs(r.v)<.01)r.v=0;
      const inertia=c.mass*(c.wheelbase**2+r.width**2)/12;
      r.omega+=clamp((yawTorque-r.omega*1.8)/inertia,-c.maxYawAcceleration,c.maxYawAcceleration)*dt;
      if(demand.hold&&Math.abs(r.omega)<.01)r.omega=0;
    }else{r.v*=Math.exp(-.03*dt);r.omega*=Math.exp(-.1*dt);}
    // Ground drive speed limits do not arbitrarily remove ballistic launch energy.
    if(!r.airborne)r.v=clamp(r.v,-c.labSpeedLimit*1.1,c.labSpeedLimit*1.1);
    r.omega=clamp(r.omega,-c.maxYawRate*1.1,c.maxYawRate*1.1);
    r.yaw=wrap(r.yaw+r.omega*dt);
    // With no ground traction, rotating the body cannot steer its flight velocity.
    const travelYaw=r.airborne?this.lab.takeoffYaw:r.yaw;
    r.vx=r.v*Math.cos(travelYaw);r.vy=r.v*Math.sin(travelYaw);
    r.x+=r.vx*dt;r.y+=r.vy*dt;this.metrics.distance+=Math.abs(r.v)*dt;
    if(r.airborne)this.lab.horizontalTravel=Math.hypot(r.x-this.lab.takeoffX,r.y-this.lab.takeoffY);
    this.thermal.maxWheel=Math.max(...this.wheels.map(w=>w.temperature));
    this.thermal.warning=this.thermal.maxServo>=c.servoThermalWarning||this.thermal.maxWheel>=c.wheelThermalWarning;
    this.thermal.cutoff=this.thermal.maxServo>=c.servoThermalCutoff||this.thermal.maxWheel>=c.wheelThermalCutoff;
  }
  _openCircuitVoltage(){const c=this.config;return c.packEmptyVoltage+(c.packFullVoltage-c.packEmptyVoltage)*(.15*this.battery.soc+.85*Math.sqrt(this.battery.soc));}
  _updateElectrical(dt){
    const c=this.config,b=this.battery;
    const servoPower=this.servos.reduce((sum,s)=>sum+s.voltage*s.current,0);
    // No regeneration assumed: negative motor electrical power is dissipated.
    const drivePower=this.wheels.reduce((sum,w)=>sum+Math.max(0,w.voltage*w.current),0),chargePower=this.lab.chargePower;
    const demand=servoPower/c.regulatorEfficiency+drivePower+c.electronicsPower+chargePower,voc=this._openCircuitVoltage(),R=Math.max(.0001,c.packResistance);
    const disc=voc*voc-4*R*demand,circuitCurrent=disc>0?(voc-Math.sqrt(disc))/(2*R):voc/(2*R);
    const current=clamp(circuitCurrent,0,c.packCurrentLimit),voltage=Math.max(0,voc-current*R);
    b.soc=clamp(b.soc-current*dt/(c.packCapacityAh*3600),0,1);b.ahUsed+=current*dt/3600;b.energyWh+=voltage*current*dt/3600;
    b.current=current;b.voltage=b.loadedVoltage=voltage;b.openCircuitVoltage=voc;b.power=b.totalPower=voltage*current;
    b.servoPower=servoPower;b.drivePower=drivePower;b.chargePower=chargePower;b.auxiliaryPower=c.electronicsPower;b.capacityAh=c.packCapacityAh;
    b.limited=current>=c.packCurrentLimit-.01||disc<=0;b.brownout=voltage<c.packBrownoutVoltage||b.soc<=0;b.servoBusVoltage=Math.min(c.servoVoltage,Math.max(0,voltage-2));
    b.temperature+=(current*current*R-2.2*(b.temperature-c.servoAmbient))/1800*dt;
  }
  _requestHop(o={}){
    if(this.mode!=='lab'){this._event('interlock','Hopping is disabled during assisted guidance','warning');return false;}
    if(this.emergencyStop||this.battery.brownout||this.thermal.cutoff||this.robot.airborne||!['idle','recover'].includes(this.lab.phase))return false;
    const l=this.lab;l.phase='crouch';l.timer=0;l.targetEnergy=clamp(o.energy??this.config.springDefaultEnergy,5,this.config.springMaxEnergy);
    l.energy=0;l.releasedEnergy=0;l.maxHeight=0;l.landingForce=0;l.reboundCount=0;l.balanceEnabled=false;l.virtualSupport=false;l.bounceEnabled=o.bounce??l.bounceEnabled;
    l.launchAngleDeg=clamp(o.launchAngleDeg??90,15,90);l.horizontalTravel=0;l.takeoffSpeed=0;l.verticalTakeoffSpeed=0;l.horizontalTakeoffSpeed=0;
    l.assumption='Hypothetical directed spring path; released energy is partitioned into vertical and forward ballistic motion. Launch-angle mechanism and obstacle clearance are unvalidated.';
    this.robot.targetStance=this.config.springCrouchStance;this._event('lab-hop','Spring-energy experiment requested','warning',{energy:l.targetEnergy});return true;
  }
  _updateLab(dt){
    const c=this.config,l=this.lab,r=this.robot;l.chargePower=0;
    if(this.mode!=='lab'&&!r.airborne)return;l.timer+=dt;
    if(this.emergencyStop&&!r.airborne&&!['idle','recover'].includes(l.phase)){l.phase='recover';l.timer=0;l.energy=0;l.balanceEnabled=false;l.virtualSupport=false;}
    if(l.phase==='crouch'&&Math.abs(r.stance-c.springCrouchStance)<.8&&l.timer>.55){l.phase='load';l.timer=0;}
    if(l.phase==='load'){
      const charge=Math.min(c.springChargePower,Math.max(0,this.battery.voltage*4));
      const increment=Math.min(l.targetEnergy-l.energy,charge*c.springChargeEfficiency*dt);l.energy+=increment;l.chargePower=increment/(c.springChargeEfficiency*dt);
      if(l.energy>=l.targetEnergy-1e-9&&l.timer>.35){
        l.releasedEnergy=l.energy*c.springReleaseEfficiency;l.takeoffSpeed=Math.sqrt(2*l.releasedEnergy/c.mass);
        const angle=l.launchAngleDeg*RAD;
        l.verticalTakeoffSpeed=l.takeoffSpeed*Math.sin(angle);
        l.horizontalTakeoffSpeed=l.launchAngleDeg===90?0:l.takeoffSpeed*Math.cos(angle);
        l.verticalVelocity=l.verticalTakeoffSpeed;r.v=l.horizontalTakeoffSpeed;
        l.takeoffYaw=r.yaw;l.takeoffX=r.x;l.takeoffY=r.y;l.horizontalTravel=0;
        l.energy=0;l.phase='flight';l.timer=0;l.lift=0;r.airborne=true;l.contactWheels=0;this.metrics.hopCount++;
        this._event('lab-liftoff','Abstract directed spring release / ballistic flight','info',{verticalVelocity:l.verticalTakeoffSpeed,horizontalVelocity:l.horizontalTakeoffSpeed,angleDeg:l.launchAngleDeg,mechanicalEnergy:l.releasedEnergy});
      }
    }
    if(l.phase==='flight'){
      l.lift+=l.verticalVelocity*dt-.5*c.gravity*dt*dt;l.verticalVelocity-=c.gravity*dt;l.maxHeight=Math.max(l.maxHeight,l.lift);r.vz=l.verticalVelocity;
      if(l.lift<=0&&l.verticalVelocity<0){
        l.impactVelocity=-l.verticalVelocity;l.landingForce=c.mass*c.gravity+c.mass*l.impactVelocity/c.landingContactTime;l.lift=0;
        const rebound=l.impactVelocity*c.bounceRestitution;
        if(l.bounceEnabled&&rebound>.40&&l.reboundCount<3&&!this.emergencyStop){l.verticalVelocity=rebound;l.reboundCount++;this._event('lab-rebound','Dissipative rebound in assumed contact model');}
        else{r.airborne=false;l.contactWheels=4;l.verticalVelocity=0;r.vz=0;l.phase='recover';l.timer=0;r.targetStance=c.defaultStance;this._event('lab-landing','Estimated landing impulse recorded','info',{force:l.landingForce});}
      }
    }
    if(l.phase==='recover'&&l.timer>1.1&&Math.abs(r.stance-c.defaultStance)<1&&Math.abs(r.pitch)<.03){l.phase='idle';l.timer=0;l.virtualSupport=false;if(l.autoHop&&!this.emergencyStop)this._requestHop({energy:l.targetEnergy,bounce:l.bounceEnabled,launchAngleDeg:l.launchAngleDeg});}
  }
  _updateAttitude(dt){
    const c=this.config,r=this.robot,l=this.lab,target=l.balanceEnabled&&this.mode==='lab'?c.balanceTargetAngle:0;
    // Declared idealized attitude plant: virtual torque is NOT real wheel authority.
    const inertia=c.mass*(c.wheelbase**2+r.height**2)/12,accel=c.balanceKp*(target-r.pitch)-c.balanceKd*r.pitchRate;
    l.virtualSupportTorque=l.balanceEnabled?inertia*accel+c.mass*c.gravity*r.height*Math.sin(r.pitch):0;
    r.pitchRate+=accel*dt;r.pitch+=r.pitchRate*dt;if(Math.abs(r.pitch)<.0001&&!l.balanceEnabled)r.pitch=r.pitchRate=0;
    r.roll=approach(r.roll,clamp(-r.v*r.omega*.02,-.04,.04),dt*.2);
    if(l.balanceEnabled){
      l.contactWheels=2;this.metrics.twoWheelSeconds+=dt;
      // Keep the rear wheel axle at tire-radius elevation in this imposed pose.
      r.z=c.tireRadius+(r.height-c.tireRadius)*Math.cos(r.pitch)+c.wheelbase/2*Math.sin(Math.max(0,r.pitch))+l.lift;
    }else if(!r.airborne)l.contactWheels=4;
  }
  _updateRouteMetrics(){
    if(!this.route.points.length)return;
    let remaining=Math.hypot(this.route.points[this.route.index].x-this.robot.x,this.route.points[this.route.index].y-this.robot.y),total=0;
    for(let i=1;i<this.route.points.length;i++){const d=Math.hypot(this.route.points[i].x-this.route.points[i-1].x,this.route.points[i].y-this.route.points[i-1].y);total+=d;if(i>this.route.index)remaining+=d;}
    this.route.distanceRemaining=this.route.completed?0:remaining;this.route.progress=this.route.completed?1:clamp(1-remaining/Math.max(.1,total),0,1);
  }
  _setStatus(status,reason){
    this.status=status;this.reason=reason;
    if(status!==this.lastStatus||reason!==this.lastReason){
      const stop=['BRAKING','OBSTACLE_STOP','SENSOR_HOLD','UNCERTAIN','POWER_HOLD','THERMAL_HOLD','ESTOP','CLEARANCE_HOLD'].includes(status);
      if(stop&&['GUIDING','TURNING','MANUAL'].includes(this.lastStatus))this.metrics.stopCount++;
      if(status!==this.lastStatus)this._event('state',`${status.replaceAll('_',' ')} — ${reason}`,stop?'warning':'info');
      this.lastStatus=status;this.lastReason=reason;
    }
  }
  _event(type,message,level='info',data={}){this.events.push({id:++this.eventSequence,time:this.time,type,level,message,text:message,data});if(this.events.length>80)this.events.shift();}
  snapshot(){return copy({time:this.time,scenario:this.scenario,mode:this.mode,paused:this.paused,autonomy:this.autonomy,status:this.status,reason:this.reason,emergencyStop:this.emergencyStop,robot:this.robot,servos:this.servos,wheels:this.wheels,battery:this.battery,thermal:this.thermal,route:this.route,safety:this.safety,lab:this.lab,events:this.events,metrics:this.metrics,config:this.config,provenance:PROVENANCE});}
}
export default Engine;

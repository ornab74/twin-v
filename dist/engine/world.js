/** Procedural retail test world, not a real store survey. SI metres, x/y horizontal, z up. */
export const WORLD_ASSUMPTIONS = Object.freeze({
  provenance: 'Synthetic retail layout; no real-store or radio survey',
  dimensions: '24 m × 30 m',
  anchors: 'Four surveyed, phase-stable infrastructure anchors are assumed',
  controllerBoundary: 'Unknown-object truth is available only to rendering, forward sensing and evaluation',
});
export function createWorld(options = {}) {
  if (typeof options === 'string') options = { scenario: options };
  const scenario = options.scenario || 'aisle';
  const world = {
    seed: options.seed ?? 39, scenario, time: 0, width: 24, height: 30,
    bounds: { minX: -12, maxX: 12, minY: -3.6, maxY: 26.4 },
    start: { x: 0, y: 0, z: 0, yaw: Math.PI / 2 },
    shelves: [-9, -5.4, -1.8, 1.8, 5.4, 9].map((x,i) => ({
      id:`shelf-${i}`, type:'shelf', x,y:12.4,z:0,width:1.15,depth:14,height:1.95,
      color:['#526879','#536d68','#746650'][i%3],reflectivity:0.8,
      label:['Home','Pantry','Produce','Bakery','Household','Health'][i],
    })),
    anchors:[
      {id:'AP-1',x:-10.8,y:-1.1,z:2.8}, {id:'AP-2',x:10.8,y:0.1,z:2.7},
      {id:'AP-3',x:-10.3,y:23.1,z:2.9}, {id:'AP-4',x:10.6,y:23.8,z:2.8},
    ],
    goals:[{id:'pantry',label:'Pantry · aisle 03',x:0,y:18.2},
      {id:'bakery',label:'Bakery · aisle 04',x:3.6,y:15.6},
      {id:'checkout',label:'Checkout',x:7.2,y:0.9}],
    route:[{x:0,y:0},{x:0,y:18.2}],obstacles:[],manualObstacles:[],
    sensorFaults:{packetLoss:0,interference:0,activeAnchors:4}, events:[], assumptions:WORLD_ASSUMPTIONS,
  };
  return updateWorld(world,0,scenario);
}
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const lerp=(a,b,t)=>a+(b-a)*clamp(t,0,1);
export function routeToGoal(world,goalId='pantry') {
  const goal=world.goals.find(g=>g.id===goalId)||world.goals[0];
  world.route=Math.abs(goal.x)<0.1?[{...world.start},{x:goal.x,y:goal.y}]
    :[{...world.start},{x:goal.x,y:1.6},{x:goal.x,y:goal.y}];
  world.selectedGoal=goal.id; return world.route;
}
export function updateWorld(world,time=0,scenario=world.scenario) {
  if(typeof scenario==='object')scenario=scenario.id||scenario.scenario||world.scenario;
  world.time=time;world.scenario=scenario;
  world.sensorFaults={packetLoss:0,interference:0,activeAnchors:4};
  const obstacles=[];
  const empty=['clear','lab','mobility','hop','balance','two-wheel','bounce'].includes(scenario);
  if(!empty){
    let cartX=3.7;
    if(time>=5&&time<8)cartX=lerp(3.7,0,(time-5)/3);
    else if(time>=8&&time<18)cartX=0;
    else if(time>=18&&time<22)cartX=lerp(0,-3.7,(time-18)/4);
    else if(time>=22)cartX=-3.7-1.35*(time-22);
    if(time<29)obstacles.push({id:'crossing-cart',type:'cart',x:cartX,y:3.7,z:0,
      width:.72,depth:.96,height:1.05,radius:.58,reflectivity:.88,
      vx:time>=5&&time<8?-3.7/3:time>=18&&time<22?-3.7/4:time>=22?-1.35:0,vy:0,
      color:'#e1a55b',label:'Crossing cart'});
    if(['pedestrian','crowd'].includes(scenario)){
      obstacles.length=0;
      const px=time<4?3:time<8?lerp(3,0,(time-4)/4):time<15?0:lerp(0,-8,(time-15)/7);
      if(time<22)obstacles.push({id:'crossing-person',type:'person',x:px,y:4.0,z:0,width:.5,depth:.45,height:1.7,radius:.3,reflectivity:.58,vx:0,vy:0,color:'#53b9c5',label:'Crossing pedestrian'});
    }
    if(scenario==='blocked'||scenario==='obstacle')obstacles.push({
      id:'stationary-box',type:'box',x:0,y:7.2,z:0,width:.8,depth:.75,height:.7,
      radius:.55,reflectivity:.6,vx:0,vy:0,color:'#bd8050',label:'Stationary box'});
    if(['weak','weak-target','csi-blind-spot'].includes(scenario)){
      obstacles.length=0;
      obstacles.push({id:'weak-floor-target',type:'box',x:0,y:4.1,z:0,
        width:.48,depth:.42,height:.16,radius:.32,reflectivity:.003,vx:0,vy:0,
        color:'#a99572',label:'Weak RF floor target · may be missed'});
    }
    if(['dropout','outage'].includes(scenario)&&time>=7&&time<16)world.sensorFaults.packetLoss=1;
    if(['multipath','interference'].includes(scenario))world.sensorFaults.interference=.03;
    if(scenario==='single-anchor')world.sensorFaults.activeAnchors=1;
  }
  world.obstacles=[...obstacles,...(world.manualObstacles||[])]; return world;
}
export function obstacleBounds(o){return{minX:o.x-o.width/2,maxX:o.x+o.width/2,minY:o.y-o.depth/2,maxY:o.y+o.depth/2};}
/** Evaluation only: true clearance is NOT a sensor/controller input. */
export function evaluateClearance(world,robot,radius=robot.radius||.55){
  let clearance=Infinity,nearestId=null;
  for(const o of [...world.shelves,...world.obstacles]){
    const b=obstacleBounds(o),dx=Math.max(b.minX-robot.x,0,robot.x-b.maxX),dy=Math.max(b.minY-robot.y,0,robot.y-b.maxY);
    let d=Math.hypot(dx,dy)-radius;
    if(dx===0&&dy===0)d=-radius-Math.min(robot.x-b.minX,b.maxX-robot.x,robot.y-b.minY,b.maxY-robot.y);
    if(d<clearance){clearance=d;nearestId=o.id;}
  }
  const b=world.bounds,w=Math.min(robot.x-b.minX,b.maxX-robot.x,robot.y-b.minY,b.maxY-robot.y)-radius;
  if(w<clearance){clearance=w;nearestId='boundary';}
  return{clearance,nearestId,collision:clearance<=0,source:'evaluation-only ground truth'};
}
/** Used only by the synthetic forward channel model. */
export function segmentIntersectsBox(a,b,box){
  const bounds=box.minX===undefined?obstacleBounds(box):box;let low=0,high=1;
  for(const axis of ['x','y']){
    const d=b[axis]-a[axis],min=bounds[axis==='x'?'minX':'minY'],max=bounds[axis==='x'?'maxX':'maxY'];
    if(Math.abs(d)<1e-9){if(a[axis]<min||a[axis]>max)return false;}
    else{let p=(min-a[axis])/d,q=(max-a[axis])/d;if(p>q)[p,q]=[q,p];low=Math.max(low,p);high=Math.min(high,q);if(low>high)return false;}
  }return true;
}

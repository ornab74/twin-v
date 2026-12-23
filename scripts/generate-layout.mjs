// Reproducible concept layout. Reads the actual engine geometry; no tests or app edits.
import { mkdir, writeFile } from 'node:fs/promises';
import { DEFAULT_CONFIG, geometryForStance } from '../dist/engine/model.js';

const c=DEFAULT_CONFIG, stance=35, g=geometryForStance(stance,c);
const mm=v=>v*1000, f=v=>Number(v).toFixed(1);
const p={stance,mass:c.mass,L:mm(c.armLength),R:mm(c.tireRadius),tire:mm(c.tireWidth),B:mm(c.wheelbase),hinge:mm(c.hingeSpacing),offset:mm(c.bridgeOffset),track:mm(g.track),width:mm(g.width),length:mm(g.length),bridge:mm(g.height),hingeZ:mm(g.height-c.bridgeOffset)};
const esc=s=>String(s).replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('>','&gt;');
const a=[];
const add=s=>a.push(s);
const line=(x1,y1,x2,y2,cls='edge',extra='')=>add(`<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" class="${cls}" ${extra}/>`);
const rect=(x,y,w,h,cls='part',rx=0)=>add(`<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="${rx}" class="${cls}"/>`);
const circle=(x,y,r,cls='edge')=>add(`<circle cx="${x}" cy="${y}" r="${r}" class="${cls}"/>`);
function text(x,y,s,cls='label',anchor='start',extra=''){
  add(`<text x="${x}" y="${y}" class="${cls}" text-anchor="${anchor}" ${extra}>${esc(s)}</text>`);
}
function multi(x,y,lines,cls='note',gap=22){lines.forEach((s,i)=>text(x,y+i*gap,s,cls));}
function panel(x,y,w,h,title,sub){rect(x,y,w,h,'panel',9);text(x+22,y+32,title,'panel-title');if(sub)text(x+22,y+56,sub,'small');}
function hdim(x1,x2,y,featureY,label){line(x1,featureY,x1,y+8,'extension');line(x2,featureY,x2,y+8,'extension');line(x1,y,x2,y,'dimension','marker-start="url(#dim)" marker-end="url(#dim)"');text((x1+x2)/2,y-7,label,'dim-label','middle');}
function vdim(x,y1,y2,featureX,label){line(featureX,y1,x+8,y1,'extension');line(featureX,y2,x+8,y2,'extension');line(x,y1,x,y2,'dimension','marker-start="url(#dim)" marker-end="url(#dim)"');text(x+16,(y1+y2)/2,label,'dim-label','middle',`transform="rotate(-90 ${x+16} ${(y1+y2)/2})"`);}
function adim(x1,y1,x2,y2,offset,label){const dx=x2-x1,dy=y2-y1,d=Math.hypot(dx,dy),nx=dy/d,ny=-dx/d,X1=x1+nx*offset,Y1=y1+ny*offset,X2=x2+nx*offset,Y2=y2+ny*offset;line(x1,y1,X1+nx*8,Y1+ny*8,'extension');line(x2,y2,X2+nx*8,Y2+ny*8,'extension');line(X1,Y1,X2,Y2,'dimension','marker-start="url(#dim)" marker-end="url(#dim)"');const mx=(X1+X2)/2,my=(Y1+Y2)/2; text(mx,my-7,label,'dim-label','middle',`transform="rotate(${Math.atan2(dy,dx)*180/Math.PI} ${mx} ${my})"`);}
function center(x,y,size=13){line(x-size,y,x+size,y,'center');line(x,y-size,x,y+size,'center');}
function callout(x,y,toX,toY,lines){line(x,y,toX,toY,'leader');circle(toX,toY,3,'leader-dot');multi(x+5,y-7,lines,'small',18);}
function joint(x,y,label){circle(x,y,12,'joint');circle(x,y,5,'joint-core');if(label)text(x,y+4,label,'joint-letter','middle');}
function servo(x,y,w=35,h=25,label='S'){rect(x-w/2,y-h/2,w,h,label==='S'?'servo':'swing',3);text(x,y+5,label,'servo-letter','middle');}

add(`<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="1800" height="1200" viewBox="0 0 1800 1200" role="img" aria-labelledby="title description">
<title id="title">Twin-V nominal mechanical layout, eight hinge servos and four wheel motors</title>
<desc id="description">Code-generated front, side and top views based on the simulation engine's assumed geometry at 35 degrees stance and zero swing. Dimensions in millimetres. Not a manufacturing drawing.</desc>
<metadata>${esc(JSON.stringify({source:'dist/engine/model.js',geometry:p,units:'mm',status:'assumed concept geometry, not validated'}))}</metadata>
<defs><pattern id="grid" width="20" height="20" patternUnits="userSpaceOnUse"><path d="M20 0H0V20" fill="none" stroke="#e9eff7" stroke-width=".7"/></pattern>
<marker id="dim" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse" markerUnits="userSpaceOnUse"><path d="M8 5 0 1 0 9Z" fill="#244768"/></marker>
<style>
 text{font-family:Arial,Helvetica,sans-serif;fill:#172e4b}.sheet-title{font-size:37px;font-weight:800;letter-spacing:.8px}.subtitle{font-size:17px;fill:#506b86}.panel-title{font-size:19px;font-weight:700;letter-spacing:.7px}.label{font-size:16px}.note{font-size:16px;fill:#3e5872}.small{font-size:13px;fill:#516981}.dim-label{font-size:14px;fill:#244768;paint-order:stroke;stroke:white;stroke-width:5px;stroke-linejoin:round}.panel{fill:#ffffff;fill-opacity:.85;stroke:#a5b7c9;stroke-width:1.2}.part{fill:#e8eef4;stroke:#263f58;stroke-width:1.7}.edge{fill:none;stroke:#263f58;stroke-width:1.7}.arm{stroke:#6b8196;stroke-width:16;stroke-linecap:round}.arm-inner{stroke:#edf2f6;stroke-width:10;stroke-linecap:round}.tyre{fill:#334556;stroke:#172b3e;stroke-width:1.7}.rim{fill:#e1e8ee;stroke:#496176;stroke-width:1.5}.motor{fill:#f5c482;stroke:#ad6d20;stroke-width:1.4}.servo{fill:#b9d5f2;stroke:#2c64a3;stroke-width:1.5}.swing{fill:#b7e1e3;stroke:#29767e;stroke-width:1.5}.servo-letter{font-size:13px;font-weight:700;fill:#234d78}.joint{fill:white;stroke:#263f58;stroke-width:1.7}.joint-core{fill:#617991;stroke:white;stroke-width:1}.joint-letter{font-size:10px;fill:#fff}.center{stroke:#6784a2;stroke-width:1;stroke-dasharray:10 4 2 4}.extension{stroke:#7e93a8;stroke-width:.8}.dimension{stroke:#244768;stroke-width:1;fill:none}.ground{stroke:#607b91;stroke-width:1.5}.leader{stroke:#4c6986;stroke-width:1;fill:none}.leader-dot{fill:#244768;stroke:white;stroke-width:1}.concept{fill:#f6debc;fill-opacity:.26;stroke:#bd7d31;stroke-width:1.5;stroke-dasharray:7 5}.envelope{fill:none;stroke:#9d7fa3;stroke-width:1;stroke-dasharray:7 5}.footer{font-size:14px;fill:#435e78}.ledger-title{font-size:15px;font-weight:700;fill:#244768}.ledger-value{font-size:17px;font-weight:700}.warning{font-size:14px;fill:#875515}
</style></defs><rect width="1800" height="1200" fill="#f9fbfe"/><rect width="1800" height="1200" fill="url(#grid)"/>
<rect x="14" y="14" width="1772" height="1172" rx="5" fill="none" stroke="#365573" stroke-width="2"/>`);
text(42,65,'TWIN-V / MECHANICAL CONCEPT','sheet-title');
text(43,94,'Nominal SI model projected into millimetres • 8 SSPS-105 hinge servos + 4 independent electric wheel motors','subtitle');
text(1753,53,'RESEARCH LAYOUT','panel-title','end');text(1753,81,'35° stance · 0° swing · 20 kg assumed','subtitle','end');
panel(42,123,830,478,'FRONT VIEW','Looking along the longitudinal X axis; both V frames overlap in projection.');
panel(895,123,862,478,'SIDE VIEW','Symmetric stance; left/right arms and wheels overlap in this projection.');
panel(42,622,1030,509,'TOP VIEW','Two transverse V frame planes; S/P symbols show actuator allocation, not verified mounting envelopes.');
panel(1095,622,662,509,'PARAMETERS / CONVENTIONS','Geometry imported from Engine defaults; nominal stance explicitly set to 35°.');

// Front: screen horizontal is +Y, vertical is +Z upward.
const sf=.50,fx=450,fy=535,FP=(y,z)=>[fx+y*sf,fy-z*sf];
line(185,fy,690,fy,'ground');
line(fx,213,fx,fy+8,'center');
const bridgeF=FP(0,p.bridge);rect(bridgeF[0]-25,bridgeF[1]-12,50,24,'part',3);
for(const side of [-1,1]){
  const hp=FP(side*p.hinge/2,p.hingeZ),wp=FP(side*p.track/2,p.R);
  line(hp[0],hp[1],wp[0],wp[1],'arm');line(hp[0],hp[1],wp[0],wp[1],'arm-inner');
  const width=p.tire*sf,height=2*p.R*sf;rect(wp[0]-width/2,wp[1]-height/2,width,height,'tyre',12);
  for(const off of [-.3,0,.3])line(wp[0]-width*.35,wp[1]+off*height,wp[0]+width*.35,wp[1]+off*height,'extension');
  center(...wp,20);joint(...hp);servo(hp[0],hp[1]-36,35,24,'S');servo(hp[0],hp[1]-66,35,24,'P');
}
const hf1=FP(-p.hinge/2,p.hingeZ),hf2=FP(p.hinge/2,p.hingeZ),wf1=FP(-p.track/2,p.R),wf2=FP(p.track/2,p.R);
callout(82,213,hf1[0],hf1[1],['160.0 mm hinge-centre spacing','Symmetric about the chassis centreline']);
hdim(wf1[0],wf2[0],555,fy,`${f(p.track)} axle-centre track`);
hdim(fx-p.width*sf/2,fx+p.width*sf/2,583,fy,`${f(p.width)} tyre-envelope width`);
vdim(718,fy,hf2[1],hf2[0],`${f(p.hingeZ)} hinge-axis Z`);
vdim(784,fy,bridgeF[1],bridgeF[0],`${f(p.bridge)} bridge-reference Z`);
adim(hf2[0],hf2[1],wf2[0],wf2[1],30,'500.0 joint-to-axle');
const ar=72,ax=hf2[0],ay=hf2[1],endx=ax+ar*Math.sin(stance*Math.PI/180),endy=ay+ar*Math.cos(stance*Math.PI/180);
line(ax,ay,ax,ay+94,'center');
add(`<path d="M${ax} ${ay+ar} A${ar} ${ar} 0 0 0 ${endx} ${endy}" class="dimension"/>`);text(ax-15,ay+104,'35° from vertical','dim-label','middle');
callout(83,280,fx-40,fy-p.hingeZ*sf-42,['S: splay servo','P: fore/aft swing servo']);

// Side: +X right, +Z up. Width-neutral projected hinge positions.
const ss=.47,sx=1325,sy=535,SP=(x,z)=>[sx+x*ss,sy-z*ss];
line(968,sy,1690,sy,'ground');
const sb1=SP(-p.B/2,p.bridge),sb2=SP(p.B/2,p.bridge);rect(sb1[0]-14,sb1[1]-10,sb2[0]-sb1[0]+28,20,'part',3);
for(const sign of [-1,1]){
  const hp=SP(sign*p.B/2,p.hingeZ),wp=SP(sign*p.B/2,p.R);
  line(...hp,...wp,'arm');line(...hp,...wp,'arm-inner');circle(...wp,p.R*ss,'tyre');circle(...wp,p.R*ss*.59,'rim');circle(...wp,p.R*ss*.24,'motor');center(...wp,73);joint(...hp);
  servo(hp[0]-18,hp[1]-30,35,24,'S');servo(hp[0]+22,hp[1]-57,35,24,'P');
  text(hp[0],211,sign===1?'FRONT V':'REAR V','label','middle');
}
const sw1=SP(-p.B/2,p.R),sw2=SP(p.B/2,p.R);
hdim(sw1[0],sw2[0],560,sy,'1120.0 neutral axle-station spacing');
hdim(sx-p.length*ss/2,sx+p.length*ss/2,587,sy,`${f(p.length)} tyre-envelope length`);
const rr=[sw1[0]-p.R*ss/Math.sqrt(2),sw1[1]-p.R*ss/Math.sqrt(2)];line(...sw1,...rr,'dimension','marker-end="url(#dim)"');callout(930,410,...rr,['R120.0 tire radius']);
const cy1=SP(-80,400),cy2=SP(80,150);rect(cy1[0],cy1[1],cy2[0]-cy1[0],cy2[1]-cy1[1],'concept',6);
line(sx,cy1[1]-18,sx,cy2[1]+18,'center');
callout(1170,327,sx+36,365,['Spring-stage envelope only','No validated release or contact geometry']);
text(1325,500,'Swing neutral = 0°','small','middle');

// Top: +X right, +Y up. Full wheel envelope is dimensioned, not servo housings.
const st=.43,tx=555,ty=870,TP=(x,y)=>[tx+x*st,ty-y*st];
rect(tx-p.length*st/2,ty-p.width*st/2,p.length*st,p.width*st,'envelope');
rect(tx-p.B*st/2-14,ty-18,p.B*st+28,36,'part',3);
line(tx-p.length*st/2-20,ty,tx+p.length*st/2+20,ty,'center');
for(const signX of [-1,1]){
  const X=signX*p.B/2;
  line(tx+X*st,ty-p.width*st/2-12,tx+X*st,ty+p.width*st/2+12,'center');
  for(const side of [-1,1]){
    const hp=TP(X,side*p.hinge/2),wp=TP(X,side*p.track/2);
    line(...hp,...wp,'arm');line(...hp,...wp,'arm-inner');
    rect(wp[0]-p.R*st,wp[1]-p.tire*st/2,2*p.R*st,p.tire*st,'tyre',8);
    const my=wp[1]+side*(p.tire/2+24)*st;rect(wp[0]-18,my-10,36,20,'motor',3);text(wp[0],my+4,'M','servo-letter','middle');
    center(...wp,12);joint(...hp);
    servo(hp[0]-27,hp[1],32,25,'S');servo(hp[0]+27,hp[1],32,25,'P');
  }
  text(tx+X*st,665,signX===1?'FRONT FRAME':'REAR FRAME','label','middle');
}
hdim(tx-p.B*st/2,tx+p.B*st/2,1077,ty+p.width*st/2,'1120.0 axle-station spacing');
hdim(tx-p.length*st/2,tx+p.length*st/2,1107,ty+p.width*st/2,`${f(p.length)} tyre-envelope length`);
vdim(937,ty-p.width*st/2,ty+p.width*st/2,tx+p.length*st/2,`${f(p.width)} tyre-envelope width`);
vdim(1000,ty-p.track*st/2,ty+p.track*st/2,tx+p.B*st/2,`${f(p.track)} axle-centre track`);
line(88,1038,153,1038,'dimension','marker-end="url(#dim)"');text(158,1043,'+X / forward','small');
line(88,1038,88,973,'dimension','marker-end="url(#dim)"');text(78,962,'+Y','small');
multi(72,919,['M = wheel motor','4 independent drives'],'small',19);

// Compact model ledger and dimensional scope.
const lx=1118;let ly=709;
const rows=[['Arm length, joint centre → axle','500.0 mm'],['Tire radius / modeled tire width','120.0 / 100.0 mm'],['Front–rear axle-station spacing','1120.0 mm'],['Top hinge-centre spacing','160.0 mm'],['Bridge-reference offset above hinge','75.0 mm'],['Nominal stance / fore-aft swing','35° / 0°'],['Assumed total mass','20.0 kg']];
for(const [key,value]of rows){text(lx,ly,key,'note');text(1733,ly,value,'ledger-value','end');line(lx,ly+12,1733,ly+12,'extension');ly+=35;}
text(lx,970,'ACTUATION ALLOCATION','ledger-title');
multi(lx,994,['4 × splay servos + 4 × fore/aft swing servos','Two hinge axes per arm; four SSPS-105 units at each top V.','4 × independent electric wheel motors; drive parameters assumed.'],'note',23);
multi(lx,1073,['Dimensions locate model joint/axle centres and nominal tire bounds.','Servo symbols and spring envelope are schematic; no housing fit verified.','Bridge-reference Z is not the total assembled equipment height.'],'small',19);
text(42,1160,'CONCEPT ONLY — Assumed geometry; no manufacturing tolerances, clearance certification, stress/FEA or physical validation.','footer');
text(1755,1160,'No verified invention novelty','footer','end');
text(42,1180,'Source: geometryForStance(35, DEFAULT_CONFIG) • Swing axes neutral • Wheel-envelope dimensions exclude equipment protrusions','small');
text(1755,1180,'VECTOR / mm','small','end');add('</svg>');

const scad=`// Twin-V mechanical concept. Units: millimetres.
// Generated from dist/engine/model.js defaults at stance 35 degrees.
// Unvalidated concept: no manufacturing tolerances, FEA, mechanism clearances,
// calibrated dynamics, blind-guide safety or invention-novelty claim.
// Servo/motor solids are allocation envelopes, not manufacturer CAD.
$fn=64;
arm_length=${p.L}; tire_radius=${p.R}; tire_width=${p.tire}; wheelbase=${p.B};
hinge_spacing=${p.hinge}; bridge_offset=${p.offset}; stance_deg=${p.stance};
assumed_mass_kg=${p.mass};
track=hinge_spacing+2*arm_length*sin(stance_deg);
hinge_z=tire_radius+arm_length*cos(stance_deg);
bridge_z=hinge_z+bridge_offset;
show_servo_envelopes=true;
show_spring_concept=false; // Optional schematic only; no verified mechanism.

module bar_between(a,b,r=15){hull(){translate(a)sphere(r=r);translate(b)sphere(r=r);}}
module wheel(x,y){
  color([.13,.18,.24])translate([x,y,tire_radius])rotate([90,0,0])cylinder(h=tire_width,r=tire_radius,center=true);
  color([.68,.73,.79])translate([x,y,tire_radius])rotate([90,0,0])cylinder(h=tire_width+2,r=tire_radius*.60,center=true);
  color([.90,.56,.19])translate([x,y-sign(y)*(tire_width/2+25),tire_radius])rotate([90,0,0])cylinder(h=50,r=43,center=true);
}
module servo_pair(x,y){
  // One splay and one fore/aft swing channel per arm. Schematic envelopes only.
  color([.25,.48,.73])translate([x+70,y,hinge_z+59])cube([132,55,118],center=true);
  color([.25,.62,.64])translate([x-35,y+sign(y)*34,hinge_z+59])cube([55,132,118],center=true);
}
module frame(x){
  for(s=[-1,1]){
    a=[x,s*hinge_spacing/2,hinge_z];b=[x,s*track/2,tire_radius];
    color([.65,.70,.76])bar_between(a,b,17);
    color([.31,.39,.49])translate(a)rotate([0,90,0])cylinder(h=70,r=35,center=true);
    color([.31,.39,.49])translate(b)rotate([90,0,0])cylinder(h=140,r=24,center=true);
    wheel(x,s*track/2);
    if(show_servo_envelopes)servo_pair(x,s*hinge_spacing/2);
  }
  color([.69,.74,.80])bar_between([x,-hinge_spacing/2,hinge_z],[x,hinge_spacing/2,hinge_z],20);
}
frame(-wheelbase/2);frame(wheelbase/2);
color([.73,.78,.84])bar_between([-wheelbase/2,0,bridge_z],[wheelbase/2,0,bridge_z],28);
if(show_spring_concept){
  color([.91,.62,.24,.35])translate([0,0,hinge_z*.60])cylinder(h=250,r=65,center=true);
  color([.91,.62,.24])bar_between([0,0,120],[0,0,bridge_z],8);
}
// Preview ground reference (not included as a solid in exports).
%translate([0,0,-4])cube([1700,1200,8],center=true);
`;
await mkdir(new URL('../docs/',import.meta.url),{recursive:true});
await writeFile(new URL('../docs/twin-v-mechanical-layout.svg',import.meta.url),a.join('\n'));
await writeFile(new URL('../docs/twin-v-concept.scad',import.meta.url),scad);
console.log(JSON.stringify({generated:['docs/twin-v-mechanical-layout.svg','docs/twin-v-concept.scad'],parameters:p},null,2));

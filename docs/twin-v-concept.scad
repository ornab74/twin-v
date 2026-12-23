// Twin-V mechanical concept. Units: millimetres.
// Generated from dist/engine/model.js defaults at stance 35 degrees.
// Unvalidated concept: no manufacturing tolerances, FEA, mechanism clearances,
// calibrated dynamics, blind-guide safety or invention-novelty claim.
// Servo/motor solids are allocation envelopes, not manufacturer CAD.
$fn=64;
arm_length=500; tire_radius=120; tire_width=100; wheelbase=1120;
hinge_spacing=160; bridge_offset=75; stance_deg=35;
assumed_mass_kg=20;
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

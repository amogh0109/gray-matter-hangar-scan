// SPDX-License-Identifier: MIT
// Run node tools/scanner/build.mjs in the repository. Dimensions here are mm.
import * as T from 'three';
import { GLTFExporter } from 'three/addons/exporters/GLTFExporter.js';
import { mergeGeometries, mergeVertices, toCreasedNormals } from 'three/addons/utils/BufferGeometryUtils.js';
import { writeFileSync } from 'node:fs';

const scene = new T.Scene();
scene.name = 'UTM-30LX-EW vertical profiler';
scene.userData = {origin:[0,0,0], units:'m', axes:'X forward, Y left, Z up',
  beam:'[0, cos(theta), sin(theta)]', mountHeight:0.302, license:'MIT'};
const parts = new Map();
function finish(name,color,roughness,metalness=0,emissive=0) {
  const m = new T.MeshStandardMaterial({name,color,roughness,metalness,emissive});
  parts.set(m,[]);
  return m;
}
const resin=finish('Polycarbonate',0x30343b,.48);
const black=finish('Seals',0x10151c,.75);
const cover=finish('Cover',0x222731,.34);
const glass=finish('Smoked optical window',0x172533,.16,.12);
const blue=finish('Blue acrylic',0x14527e,.24);
const alloy=finish('Bead blasted aluminium',0x9aafbb,.44,.46);
const steel=finish('Stainless hardware',0xd6e0e1,.36,.55);
const oxide=finish('Black oxide',0x434a53,.39,.42);
const yellow=finish('Laser classification',0xffc63a,.53);
const green=finish('Power',0x72ffac,.24,0,0x20cb62);
const red=finish('Operation',0xff5845,.24,0,0xeb1906);
const X = new T.Matrix4().makeBasis(new T.Vector3(0,1,0),new T.Vector3(0,0,1),new T.Vector3(1,0,0));
const Y = new T.Matrix4().makeRotationX(-Math.PI/2);
const Z = new T.Matrix4();
const sides=[-1,1], pi=Math.PI;
function add(m,g,axis=Z,x=0,y=0,z=0){
  g.deleteAttribute('uv');
  parts.get(m).push((g.index ? g.toNonIndexed() : g).applyMatrix4(axis).translate(x,y,z));
}
function rect(w,h,r,x=0,y=0) {
  const s=new T.Shape(), a=w/2-r, b=h/2-r;
  for(let i=0;i<4;i++)
    s.absarc(x+(i===1||i===2?-a:a),y+(i>=2?-b:b),r,i*pi/2,(i+1)*pi/2,false);
  return s;
}
function circle(x,y,r){ return new T.Path().absarc(x,y,r,0,pi*2,false); }
function extrude(m,axis,p,shape,d,b=0){
  const g=new T.ExtrudeGeometry(shape,{depth:d-2*b,curveSegments:4,
    bevelEnabled:b>0,bevelThickness:b,bevelSize:b,bevelSegments:2});
  add(m,toCreasedNormals(g.translate(0,0,b),.85),axis,...p);
}
function plate(m,axis,p,w,h,d,r,b=0,holes=[]){
  const shape=rect(w-2*b,h-2*b,r-b);
  shape.holes=holes;
  extrude(m,axis,p,shape,d,b);
}
function cyl(m,axis,p,r,d,r2=r,n=24){
  const g=new T.CylinderGeometry(r2,r,d,n).rotateX(pi/2).translate(0,0,d/2);
  add(m,g,axis,...p);
}
function bolt(axis,p,dir=1,r=2.8){
  const at=h=>new T.Vector3(0,0,dir*h).applyMatrix4(axis).add(new T.Vector3(...p)).toArray();
  cyl(oxide,axis,at(dir>0?0:.5),r+.65,.5);
  cyl(steel,axis,at(dir>0?.5:2.6),r,2.1);
  cyl(black,axis,at(dir>0?2.6:2.68),r*.52,.08,r*.52,6);
}

// Electronics base, with cast fins, rubber seam and four screw towers.
plate(cover,X,[-61,0,0],58.4,58.4,14.6,3,.45);
for(const s of sides){
  for(let i=-3;i<=3;i++){
    const u=i*6.8;
    plate(resin,X,[-61,30*s,u],2,3.55,14.7,.8,.27);
    if(s>0 || Math.abs(i)<2)
      plate(resin,X,[-61,u,30*s],3.55,2,14.7,.8,.27);
  }
  for(const t of sides) plate(resin,X,[-61,s*27,t*27],7.5,7.5,15,2.8,.5);
}
plate(resin,X,[-46.5,0,0],62,62,3.5,3.8,.48);
plate(black,X,[-43,0,0],59,59,1,4,.2);
plate(resin,X,[-42,0,0],58.7,58.7,19.3,7,.77);
plate(cover,X,[-22.8,0,0],56,56,2.9,8,.8);
for(const s of sides) for(const t of sides){
  cyl(cover,X,[-42,s*26.5,t*26.5],3.45,3);
  cyl(black,X,[-39,s*26.5,t*26.5],2.15,.2);
  cyl(oxide,X,[-38.8,s*26.5,t*26.5],1.5,.14,1.5,6);
}

// 28 mm tapered optical window. Rear stiffener stays in the blind sector.
cyl(black,X,[-20.5,0,0],25.35,1,25.35,80);
cyl(glass,X,[-20,0,0],25,28,22.2,96);
plate(cover,X,[-21,0,-25],14.5,8.6,30,2,.64);
cyl(black,X,[7.5,0,0],22.75,1.3,23.3,80);
cyl(blue,X,[8.6,0,0],26.1,8,27.65,80);
cyl(cover,X,[16.5,0,0],28,7.5,27.3,80);
plate(cover,X,[17,0,0],45,45,9.1,10,1.8);
cyl(resin,X,[24,0,0],27.3,2.12,25.3,80);
// Four lobes of the moulded cap, inset screw heads and center embossing.
for(const s of sides) for(const t of sides){
  plate(blue,X,[9,s*19,t*19],16,16,8,5,.9);
  plate(cover,X,[16.6,s*19,t*19],16,16,9.76,5,1.48);
  cyl(black,X,[26.35,s*19.5,t*19.5],3.25,.04);
  cyl(oxide,X,[26.39,s*19.5,t*19.5],2.34,.05);
  cyl(black,X,[26.44,s*19.5,t*19.5],1.35,.05,1.35,6);
}
plate(cover,X,[26.08,0,0],25,25,.19,2.6,.08);
plate(resin,X,[26.27,0,0],22.8,22.8,.11,2);
plate(black,X,[10,0,25],13,4,6,1.8,.48);
for(const s of sides){
  cyl(oxide,Z,[13,3.5*s,26.96],1.8,.24);
  cyl(s===1?red:green,Z,[13,3.5*s,27.2],1.25,.54,1.04);
}

// Original block lettering. Geometry keeps the file free of external fonts and textures.
const glyph={
 H:'99f99', O:'69996', K:'9acA9', U:'99996', Y:'99644', T:'e4444', M:'9ff99',
 '-':'00e00', 3:'e161e', 0:'69996', L:'8888f', X:'99699', E:'f8e8f',
 W:'999f6', C:'78887', A:'69f99', S:'7861e', 1:'4c44e', ' ':'00000'
};
function legend(m,axis,p,label,step){
  [...label].forEach((c,i)=>[...glyph[c]].forEach((line,j)=>{
    const bits=parseInt(line,16);
    for(let k=0;k<4;k++){
      if(!(bits & (8>>k))) continue;
      const start=k;
      while(k<3 && (bits & (8>>(k+1)))) k++;
      const x=(5*i+(start+k)/2-2.5*label.length+1)*step;
      add(m,new T.PlaneGeometry(step*(k-start+1),step).translate(x,step*(2-j),0),axis,...p);
    }
  }));
}
legend(oxide,X,[26.46,0,0],'HOKUYO',.61);
plate(yellow,Z,[-32,0,29.25],12,28,.24,.7);
plate(black,Z,[-32,0,29.49],10.6,26.6,.07,.46);
plate(yellow,Z,[-32,0,29.56],9.6,25.6,.06,.32);
const labelAxis=new T.Matrix4().makeRotationZ(pi/2);
legend(black,labelAxis,[-34.1,0,29.67],'CLASS 1',.51);
legend(black,labelAxis,[-30,0,29.67],'UTM-30LX-EW',.42);

// 195 mm high bridge, 43.5 mm posts to the rigid deck (not the rotating LDS).
const slots=[];
for(const s of sides){
  slots.push(circle(-34,15.5*s,5.5)); // relative to bridge centre
  slots.push(rect(50,9,4,12,21.8*s));
  for(const x of [-40,32]){
    const y=40*s;
    slots.push(circle(x+11,y,2.2));
    cyl(oxide,Z,[x,y,-150.5],5.55,1.5);
    cyl(alloy,Z,[x,y,-149],4.45,40.5,4.45,6);
    cyl(oxide,Z,[x,y,-108.5],5.55,1.5);
    bolt(Z,[x,y,-104],1,3.45);
  }
}
slots.push(rect(60,25,6,13,0));
plate(alloy,Z,[-11,0,-107],108,96,3,7,.42,slots);

// Rear heat spreader. 53 mm mounting pattern. Lightening slots below the case.
const holes=[];
for(const s of sides){
  holes.push(rect(16,46,6,16*s,-32));
  for(const t of sides){
    holes.push(circle(s*26.5,t*26.5+34.5,1.82));
    bolt(X,[-64,26.5*s,26.5*t],-1);
  }
}
plate(alloy,X,[-64,0,-34.5],72,139,3,5,.42,holes);
for(const s of sides){
  // Gussets with triangular cutouts, mirrored about the robot centreline.
  const path=points=>new T.Shape(points.map(([x,z])=>new T.Vector2(x,-z)));
  const gusset=path([[-61,-104],[-5,-104],[-5,-98],[-55,-34],[-61,-34]]);
  gusset.holes.push(path([[-54,-96],[-16,-96],[-54,-48]]));
  extrude(alloy,Y,[0,30*s-1.4,0],gusset,2.8,.24);
  // Power and Ethernet feedthroughs and flexible leads.
  const y=15.5*s;
  cyl(black,Z,[-54,y,-35],5,6);
  cyl(oxide,Z,[-54,y,-37],3.8,2,5);
  for(let i=0;i<4;i++) cyl(black,Z,[-54,y,-38-i*1.6],3.7-i*.2,1.2);
  const curve=new T.CatmullRomCurve3([[-54,-35],[-54,-47],[-49,-67],[-45,-88],[-45,-150.5]]
    .map(([x,z])=>new T.Vector3(x,y,z)));
  add(s===1?cover:black,new T.TubeGeometry(curve,24,2.65,12,false));
  cyl(black,Z,[-45,y,-107.7],6.32,4.5);
  cyl(oxide,Z,[-45,y,-103.2],4.7,.55);
  cyl(black,Z,[-45,y,-150.5],5.45,2);
}

// Group by surface to keep draw calls independent of the number of fasteners.
for(const [mat,list] of parts){
  const g=mergeVertices(mergeGeometries(list),.0001);
  g.scale(.001,.001,.001);
  const mesh=new T.Mesh(g,mat);
  mesh.name=mat.name;
  scene.add(mesh);
}
globalThis.FileReader=class {
  async readAsArrayBuffer(blob){ this.result=await blob.arrayBuffer(); this.onloadend(); }
};
const file=await new GLTFExporter().parseAsync(scene,{binary:true,trs:true});
writeFileSync(new URL('../../public/scanner/scanner.glb',import.meta.url),new Uint8Array(file));
console.log(file.byteLength,'bytes',new T.Box3().setFromObject(scene));


// SPDX-License-Identifier: MIT
import { readFileSync } from 'node:fs';
import assert from 'node:assert/strict';
import * as T from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

async function load(path) {
  const bytes=readFileSync(new URL('../../public/'+path,import.meta.url));
  const doc=JSON.parse(bytes.toString('utf8',20,20+bytes.readUInt32LE(12)));
  assert.equal(doc.buffers.length,1);
  assert(!doc.buffers[0].uri && !doc.images);
  const {scene}=await new GLTFLoader().parseAsync(Uint8Array.from(bytes).buffer,'');
  scene.updateMatrixWorld(true);
  return scene;
}
const m=await load('scanner/scanner.glb');
const robot=await load('robot/robot.glb');
const V=(...args)=>new T.Vector3(...args);
const near=(a,b)=>assert(Math.abs(a-b)<1e-6,a+' != '+b);
const bounds=new T.Box3().setFromObject(m);
near(bounds.min.z+.302,.1515);
near(bounds.max.z+.302,.337);
near(new T.Box3().setFromObject(robot).max.z,.191);
const cast=new T.Raycaster();
for(const x of [-40,32])for(const y of [-40,40]){
  cast.set(V(x/1000,y/1000,.302),V(0,0,-1));
  near(cast.intersectObject(robot)[0].point.z,.1515);
  cast.set(V(x/1000,y/1000,-.2),V(0,0,1));
  near(cast.intersectObject(m)[0].point.z,-.1505);
}
// Partitions must stay external to the optical window. Include the full
// 270-degree hardware sector, beyond the simulation's 184-degree crop.
const optics=m.getObjectByName('Smoked_optical_window');
assert(optics);
for(const obj of m.children) obj.material.side=T.DoubleSide;
for(let i=-180;i<=900;i++){
  const a=i*Math.PI/720;
  cast.set(V(),V(0,Math.cos(a),Math.sin(a)));
  const hits=cast.intersectObject(m);
  assert(hits.length && hits.every(h=>h.object===optics),'Beam obstruction at '+i/4);
}
let triangles=0,volume=0;
for(const obj of m.children){
  const {index,attributes:{normal,position}}=obj.geometry;
  for(let j=0;j<normal.count;j++) near(V().fromBufferAttribute(normal,j).length(),1);
  for(let i=0;i<index.count;i+=3){
    const [a,b,c]=[0,1,2].map(j=>V().fromBufferAttribute(position,index.getX(i+j)));
    assert(new T.Triangle(a,b,c).getArea()>1e-15);
    if(obj.material.name==='Bead blasted aluminium')volume+=a.dot(b.cross(c))/6;
    triangles++;
  }
}
console.log('Verified',triangles,'triangles, 4 deck contacts and 1081 beams.');
console.log('Nominal aluminium mass (g)', Math.round(volume*2.70e6));

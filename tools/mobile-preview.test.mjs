import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {Vector3} from 'three';
import {assembly,timeline} from '../src/mobile-motion.js';

const read=name=>readFileSync(new URL('../public/mobile/'+name,import.meta.url));
const [route,poses,parts]=['route','poses','parts'].map(name=>JSON.parse(read(name+'.json')));
const motion=timeline(route);

test('proposal uses nine streams and does not claim execution or gain',()=>{
  assert.equal(route.status,'proposal_only');
  assert.equal(route.executionAllowed,false);
  assert.equal(route.coverageGain,null);
  assert.equal(route.newMobileReturns,0);
  assert.deepEqual(route.sources.map(s=>s.file),Array.from({length:9},(_,i)=>
    (i<4?'fixed':i<8?'raised':'roof')+'/'+(i+1)+'.bin'));
  assert.ok(motion.visits.length>0);
  assert.equal(motion.visits.length,route.stops.length);
  assert.deepEqual(motion.sample(0).xy,route.path[0]);
  assert.deepEqual(motion.sample(motion.duration).xy,route.path.at(-1));
  assert.equal(motion.sample(motion.duration).arm,0);
});

test('all six axes move and match the proposed camera position at each stop',()=>{
  assert.deepEqual(route.assumedMountM,poses.mount);
  const robot=assembly(parts,read('parts.bin').buffer,poses,route.stops);
  assert.equal(robot.joints.length,6);
  const moved=new Set();
  for(const [i,visit] of motion.visits.entries()){
    const stop=route.stops[i],pose=motion.sample(visit.at);
    assert.deepEqual(pose.xy,route.path[stop.index]);
    assert.equal(pose.arm,1);
    robot.apply(pose);
    robot.joints.forEach((joint,j)=>{
      assert.ok(Math.abs(joint.rotation.z-stop.jointsRad[j])<1e-10);
      if(Math.abs(joint.rotation.z-poses.stow[j])>1e-6)moved.add(j);
    });
    const optical=robot.joints.at(-1).localToWorld(new Vector3(0,0,route.assumedFlangePlusZM));
    assert.ok(optical.distanceTo(new Vector3(...stop.camera))<1e-6);
  }
  assert.equal(moved.size,6);
});

test('bad route indices and illegal joint angles are rejected',()=>{
  assert.throws(()=>timeline({...route,stops:[{index:route.path.length,aim:[1,2,3]}]}),/Invalid route/);
  assert.throws(()=>assembly(parts,new ArrayBuffer(0),poses,[{jointsRad:Array(6).fill(100)}]),/six-axis/);
});

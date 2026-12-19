import * as T from 'three';

const vector=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(Number.isFinite);
const mix=T.MathUtils.lerp;
const heading=([x,y],[u,v])=>Math.atan2(v-y,u-x);

// Preview units only. No physical speeds or acquisition times are inferred.
export function timeline({path,stops}){
  if(!Array.isArray(path)||path.length<2||!path.every(p=>vector(p,2))||
    !Array.isArray(stops)||!stops.every((s,i)=>Number.isInteger(s.index)&&s.index>=0&&
    s.index<path.length&&vector(s.aim,3)&&(!i||s.index>=stops[i-1].index))){
    throw Error('Invalid route path or stop references');
  }
  let duration=0,stop=0,pose={xy:path[0],yaw:heading(path[0],path[1]),arm:0,index:0};
  const segments=[],visits=[];
  function add(length,phase,changes,visit=null){
    const next={...pose,...changes};
    if(length>0)segments.push({start:duration,end:duration+length,phase,from:pose,to:next,visit});
    duration+=length;
    pose=next;
  }
  function turn(yaw){
    const d=yaw-pose.yaw,angle=Math.atan2(Math.sin(d),Math.cos(d));
    add(Math.abs(angle)/Math.PI,'Turn',{yaw:pose.yaw+angle});
  }
  for(const [index,xy] of path.entries()){
    if(index){
      const distance=Math.hypot(xy[0]-pose.xy[0],xy[1]-pose.xy[1]);
      if(distance)turn(heading(pose.xy,xy));
      add(distance,'Travel',{xy,index});
    }
    while(stops[stop]?.index===index){
      const {aim,yaw,jointsRad}=stops[stop];
      turn(yaw??heading(xy,aim));
      const visit={number:++stop,aim,jointsRad,at:duration+1.5};
      visits.push(visit);
      add(1.2,'Extend',{arm:1},visit);
      add(.6,'Inspect pose',{},visit);
      add(1.2,'Stow',{arm:0},visit);
    }
  }
  if(!duration)throw Error('Route contains no movement');
  function sample(time){
    const t=T.MathUtils.clamp(time,0,duration);
    let lo=0,hi=segments.length-1;
    while(lo<hi){
      const mid=(lo+hi)>>1;
      if(segments[mid].end<t)lo=mid+1;else hi=mid;
    }
    const {start,end,from,to,phase,visit}=segments[lo];
    const f=(t-start)/(end-start),ease=f*f*(3-2*f);
    return {xy:from.xy.map((x,i)=>mix(x,to.xy[i],f)),index:from.index,
      yaw:mix(from.yaw,to.yaw,ease),arm:mix(from.arm,to.arm,ease),phase,visit};
  }
  return {duration,sample,visits};
}

export function assembly(parts,buffer,poses,stops=[]){
  const {mount,stow,inspect}=poses;
  const links=parts.arm.filter(link=>link.limits);
  if(!vector(mount,3)||links.length!==6||![stow,inspect,...stops.map(s=>s.jointsRad??inspect)].every(q=>vector(q,6)&&
    links.every(({limits:[lo,hi]},i)=>lo<=q[i]&&q[i]<=hi))){
    throw Error('Expected a mount and two valid six-axis poses');
  }
  const root=new T.Group(),joints=[];
  let cursor=0;
  function mesh(parent,spec,color){
    const geo=new T.BufferGeometry();
    geo.setAttribute('position',new T.BufferAttribute(new Float32Array(buffer,cursor,spec.vertices*3),3));
    cursor+=spec.vertices*12;
    geo.setIndex(new T.BufferAttribute(new Uint32Array(buffer,cursor,spec.indices),1));
    cursor+=spec.indices*4;
    geo.computeVertexNormals();
    const part=new T.Mesh(geo,new T.MeshStandardMaterial({color,roughness:.54,metalness:.12,side:T.DoubleSide}));
    part.name=spec.name;
    parent.add(part);
  }
  parts.base.forEach((spec,i)=>mesh(root,spec,i?0x2676b7:0x263748));
  let parent=new T.Group();
  parent.position.fromArray(mount);
  root.add(parent);
  for(const spec of parts.arm){
    if(spec.limits){
      // URDF fixed-axis roll/pitch/yaw, then rotation around local Z.
      const origin=new T.Group(),pivot=new T.Group();
      origin.position.fromArray(spec.xyz);
      origin.rotation.set(...spec.rpy,'ZYX');
      parent.add(origin);
      origin.add(pivot);
      joints.push(pivot);
      parent=pivot;
    }
    // Visual offsets and orientations are already in the vertex buffer.
    mesh(parent,spec,joints.length%2?0x156cb0:0xe5edf2);
  }
  if(cursor!==buffer.byteLength)throw Error('Robot geometry size mismatch');
  function apply({xy,yaw,arm,visit}){
    root.position.set(...xy,0);
    root.rotation.z=yaw;
    const target=visit?.jointsRad??inspect;
    joints.forEach((joint,i)=>{joint.rotation.z=mix(stow[i],target[i],arm)});
  }
  return {root,joints,apply};
}

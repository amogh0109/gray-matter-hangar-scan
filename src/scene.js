import * as T from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

const V = (x,y,z) => new T.Vector3(x,y,z);
const steel = (color, extra={}) => new T.MeshStandardMaterial({color,roughness:.74,metalness:.07,side:T.DoubleSide,...extra});
function mesh(g,m,parent) {
  const obj = new T.Mesh(g,m);
  parent.add(obj);
  return obj;
}

// Split by the outer perimeter so only camera-facing walls disappear.
// The simulator still uses the closed, unmodified hangar STL.
export function cutaway(geometry, group, keepDeck=false) {
  const sections = {east:[],west:[],north:[],south:[],floor:[],crane:[],roof:[]};
  if(keepDeck)sections.deck=[];
  const vertices=geometry.attributes.position.array;
  for(let i=0;i<vertices.length;i+=9) {
    const [x,y,z,a,b,c,d,e,f]=vertices.subarray(i,i+9);
    let side='crane';
    if(Math.max(z,c,f)<.01) side='floor';
    else if(Math.min(z,c,f)>=23.99) side='roof';
    else if(Math.min(x,a,d)>=38.4) side='east';
    else if(Math.max(x,a,d)<=-38.4) side='west';
    else if(Math.min(y,b,e)>=34.4) side='north';
    else if(Math.max(y,b,e)<=-34.4) side='south';
    if(keepDeck&&side!=='crane'&&Math.min(z,c,f)>11.7&&Math.max(z,c,f)<13.5)side='deck';
    sections[side].push(x,y,z,a,b,c,d,e,f);
  }
  const parts={};
  for(const [name,values] of Object.entries(sections)){
    if(!values.length)continue;
    const g=new T.BufferGeometry();
    g.setAttribute('position',new T.Float32BufferAttribute(values,3));
    g.computeVertexNormals();
    const floor=name==='floor';
    const obj=mesh(g,steel(floor?0xd9e2e5:name==='crane'?0x81959f:0xb3c4cb),group);
    if(!floor) {
      obj.add(new T.LineSegments(new T.EdgesGeometry(g,35),new T.LineBasicMaterial({color:0x627f8a,transparent:true,opacity:.34})));
    }
    obj.receiveShadow=true;
    parts[name]=obj;
  }
  geometry.dispose();
  return parts;
}

export async function createScene(host) {
  const renderer=new T.WebGLRenderer({antialias:true,alpha:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,1.75));
  renderer.shadowMap.enabled=true;
  renderer.shadowMap.type=T.PCFShadowMap;
  renderer.shadowMap.autoUpdate=false;
  host.prepend(renderer.domElement);
  const scene=new T.Scene();
  const camera=new T.PerspectiveCamera(38,1,.02,350);
  camera.up.set(0,0,1);
  const orbit=new OrbitControls(camera,renderer.domElement);
  orbit.minDistance=.25;orbit.maxDistance=305;
  orbit.maxPolarAngle=Math.PI*.498;
  const sun=new T.DirectionalLight(0xfffaf2,2.15);
  sun.position.set(22,-36,67);sun.castShadow=true;
  Object.assign(sun.shadow.camera,{left:-47,right:47,bottom:-47,top:47,near:1,far:150});
  sun.shadow.mapSize.set(2048,2048);sun.shadow.normalBias=.035;
  scene.add(sun,new T.HemisphereLight(0xffffff,0xa1b5c8,1.72));
  const [hangar,plane,asset]=await Promise.all([
    new STLLoader().loadAsync('/models/Hangar_model.stl'),
    new STLLoader().loadAsync('/models/b787_10.stl'),
    new GLTFLoader().loadAsync('/robot/robot.glb')
  ]);
  const station=new T.Group();scene.add(station);
  const walls=cutaway(hangar,station);
  const aircraft=mesh(plane,steel(0xfafcfd),scene);
  aircraft.castShadow=true;aircraft.receiveShadow=true;
  const grid=new T.GridHelper(80,40,0x769ba2,0x99acb4);
  grid.rotation.x=Math.PI/2;grid.scale.z=.9;grid.position.z=.012;
  grid.material.transparent=true;grid.material.opacity=.4;station.add(grid);
  const robot=asset.scene;scene.add(robot);
  const wheels=['wheel_left_link','wheel_right_link'].map(name=>robot.getObjectByName(name));
  const marker=document.querySelector('#marker');
  const layers={Aircraft:true,Hangar:true,'Overhead crane':false,Robot:true,Path:true,'Point cloud':true,'Scan rays':true};
  let view='overview',scan,points,route,rays,raw,frame,wheelDistance,dirty=true;
  const update=()=>{dirty=true};
  orbit.addEventListener('change',update);
  function focus(mode) {
    view=mode;
    const size=Math.max(1,1.12/camera.aspect);
    orbit.target.set(0,0,4);
    if(mode==='follow'){
      orbit.target.copy(robot.position).add(V(0,0,.21));
      camera.position.copy(orbit.target).add(V(.77,-.86,.42).applyAxisAngle(V(0,0,1),robot.rotation.z));
    }else if(mode==='top') camera.position.set(0,-.01,126*size);
    else if(mode==='cloud') camera.position.set(52*size,-66*size,32*size);
    else camera.position.set(53*size,-64*size,46*size);
    orbit.update();update();
  }
  const resize=()=>{
    renderer.setSize(host.clientWidth,host.clientHeight,false);
    camera.aspect=host.clientWidth/Math.max(1,host.clientHeight);
    camera.updateProjectionMatrix();focus(view);
  };
  new ResizeObserver(resize).observe(host); resize();
  function setScan(data,buffer){
    scan=data;raw=new Float32Array(buffer);
    wheelDistance=new Float64Array(data.frames.length);
    for(let i=1;i<data.frames.length;i++){
      const a=data.frames[i-1],b=data.frames[i];
      wheelDistance[i]=wheelDistance[i-1]+Math.hypot(b.x-a.x,b.y-a.y);
    }
    new GLTFLoader().load('/scanner/scanner.glb',gltf=>{
      gltf.scene.position.fromArray(data.origin);robot.add(gltf.scene);update();
    },undefined,()=>console.warn('Scanner model unavailable'));
    if(raw.length!==data.frames.at(-1).end*3)throw Error('Point buffer does not match the last capture.');
    for(const [obj,name] of [[aircraft,'aircraft'],[station,'hangar']]){
      obj.position.fromArray(data[name+'Offset']??[0,0,0]);
      obj.scale.setScalar(data[name+'Scale']??1);
    }
    const geo=new T.BufferGeometry();
    geo.setAttribute('position',new T.BufferAttribute(raw,3));
    const colors=new Float32Array(raw.length);
    const low=new T.Color(0x003ba3),mid=new T.Color(0x00a098),high=new T.Color(0x9ddb34),color=new T.Color();
    for(let i=0;i<raw.length;i+=3){
      const h=T.MathUtils.clamp(raw[i+2]/10,0,1);
      if(h<.5)color.copy(low).lerp(mid,2*h);else color.copy(mid).lerp(high,2*h-1);
      color.toArray(colors,i);
    }
    geo.setAttribute('color',new T.BufferAttribute(colors,3));
    points=new T.Points(geo,new T.PointsMaterial({size:2.1,sizeAttenuation:false,vertexColors:true,depthWrite:false}));
    points.renderOrder=2;
    route=new T.Line(new T.BufferGeometry().setFromPoints(data.frames.map(f=>V(f.x,f.y,.034))),new T.LineDashedMaterial({color:0xd35215,dashSize:.55,gapSize:.25}));
    route.computeLineDistances();
    const g=new T.BufferGeometry();
    g.setAttribute('position',new T.BufferAttribute(new Float32Array(6*40),3));
    rays=new T.LineSegments(g,new T.LineBasicMaterial({color:0x008877,transparent:true,opacity:.34}));
    rays.frustumCulled=false;
    scene.add(points,route,rays);
    renderer.shadowMap.needsUpdate=true;
    update();
  }
  function seek(i) {
    if(!scan||frame===i)return;
    frame=i;
    const f=scan.frames[i],prev=scan.frames[i-1]?.end??0;
    const before=robot.position.clone();
    robot.position.set(f.x,f.y,0);
    robot.rotation.z=f.yaw;
    if(view==='follow'){
      const delta=robot.position.clone().sub(before);
      camera.position.add(delta);orbit.target.add(delta);
    }
    wheels.forEach((w,j)=>{
      if(w)w.rotation.y=(wheelDistance[i]+(j?1:-1)*.08*(f.yaw-scan.frames[0].yaw))/.033;
    });
    points.geometry.setDrawRange(0,f.end);
    const attr=rays.geometry.attributes.position;
    const origin=V(...scan.origin).applyAxisAngle(V(0,0,1),f.yaw).add(robot.position);
    const count=Math.min(40,f.end-prev);
    for(let n=0;n<count;n++){
      const j=3*(prev+Math.floor(n*(f.end-prev)/count));
      attr.setXYZ(2*n,origin.x,origin.y,origin.z);
      attr.setXYZ(2*n+1,raw[j],raw[j+1],raw[j+2]);
    }
    attr.needsUpdate=true;rays.geometry.setDrawRange(0,2*count);update();
  }
  let oldAircraft;
  function draw(){
    if(!dirty)return;
    dirty=false;
    station.visible=layers.Hangar&&view!=='cloud';
    const {x,y}=camera.position;
    for(const [name,val] of Object.entries({east:x<35,west:x>-35,north:y<31,south:y>-31,crane:layers['Overhead crane'],roof:false})){
      if(walls[name])walls[name].visible=val;
    }
    aircraft.visible=layers.Aircraft&&view!=='cloud';
    if(aircraft.visible!==oldAircraft)renderer.shadowMap.needsUpdate=true;
    oldAircraft=aircraft.visible;
    robot.visible=layers.Robot&&view!=='cloud';
    if(points){
      points.visible=layers['Point cloud']||view==='cloud';
      rays.visible=layers['Scan rays']&&robot.visible;
      route.visible=layers.Path&&view!=='cloud';
    }
    renderer.render(scene,camera);
    const v=robot.position.clone().project(camera);
    marker.hidden=!robot.visible||view==='follow'||v.z>1||v.z< -1;
    marker.style.left=(v.x+1)*50+'%';marker.style.top=(1-v.y)*50+'%';
  }
  return {layers,focus,seek,draw,setScan,update};
}

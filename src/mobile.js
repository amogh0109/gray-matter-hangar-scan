import * as T from 'three';
import {Line2} from 'three/addons/lines/Line2.js';
import {LineGeometry} from 'three/addons/lines/LineGeometry.js';
import {LineMaterial} from 'three/addons/lines/LineMaterial.js';
import {assembly,timeline} from './mobile-motion.js';
import './mobile.css';

const $=s=>document.querySelector(s);
async function read(file){
  const res=await fetch('/mobile/'+file,{cache:'no-store'});
  if(!res.ok||res.headers.get('content-type')?.includes('text/html')){
    throw Error('Missing mobile/'+file+' · See README.md for setup.');
  }
  return file.endsWith('.bin')?res.arrayBuffer():res.json();
}

export async function startMobile({host,renderer,scene,camera,orbit,walls,aircraft,data}){
  document.body.classList.add('mobile');
  document.title='Robot motion preview · Scan Lab';
  $('.controls').remove();
  $('.views').remove();
  $('footer').replaceChildren();
  $('#loading').textContent='Loading proposed route and arm…';
  const [route,poses,parts,buffer]=await Promise.all(
    ['route.json','poses.json','parts.json','parts.bin'].map(read));
  if(data.stations.length!==9||route.executionAllowed!==false||route.status!=='proposal_only'||
    route.newMobileReturns!==0||route.units!=='m')throw Error('Expected a nine-station baseline and an unexecuted proposal.');
  if(route.assumedMountM?.some((x,i)=>Math.abs(x-poses.mount[i])>1e-6)){
    throw Error('Route and arm mounts differ. Regenerate the proposal with sim/mobile_plan.py.');
  }
  const motion=timeline(route),robot=assembly(parts,buffer,poses,route.stops);
  scene.add(robot.root);
  aircraft.material.color.set(0xb4c1cd);
  $('.heading').innerHTML=`<small>787-10 &nbsp; / &nbsp; MOTION PREVIEW</small>
    <h1></h1><div id="robotName">Six-axis arm · No wrist measurements</div>`;
  $('h1').textContent=route.robot;
  host.insertAdjacentHTML('beforeend',`
    <div class="safety"><b>Proposal only · Execution blocked</b><span></span></div>
    <div class="views"><button data-camera="robot">Robot close</button>
      <button data-camera="plan">Top</button><button data-camera="wide">Overview</button></div>
    <div class="joints" aria-label="Joint angles in degrees"></div>
    <div id="robotMarker" hidden>Robot</div>`);
  $('.safety span').textContent=route.requires;
  $('footer').innerHTML=`
    <div class="routeInfo"><strong id="phase"></strong>
      <span class="keyPath">Planned route · ${route.lengthM.toFixed(2)} m</span>
      <span class="keyStop">${route.stops.length} stops</span>
      <span class="baseline">S01–S09 only · <b>${(100*data.hits3/data.samples).toFixed(4)}%</b> within 3 mm</span>
    </div>
    <div class="playback">
      <button class="primary" id="toggle">Play</button><button id="restart">Reset</button>
      <input id="time" type="range" min="0" max="10000" value="0" aria-label="Preview progress">
      <select id="speed" aria-label="Preview speed"><option>1×</option><option selected>3×</option><option>8×</option></select>
      <select id="jump" aria-label="Jump to inspection stop"><option value="">Go to stop</option></select>
    </div>
    <div class="strip"><span id="support"></span><span>Illustrative movement · No scan timing or coverage gain measured</span></div>`;
  const labels=robot.joints.map((_,i)=>{
    const el=document.createElement('span');
    el.append('J'+(i+1),document.createElement('b'));
    $('.joints').append(el);
    return el.lastChild;
  });
  for(const visit of motion.visits)$('#jump').add(new Option('Stop '+visit.number,visit.at));

  // Draw the planner output verbatim. In wide views the overlay stays visible through the aircraft.
  const vertices=route.path.flatMap(([x,y])=>[x,y,.018]);
  const path=new Line2(new LineGeometry().setPositions(vertices),
    new LineMaterial({color:0x6841c6,linewidth:3,depthWrite:false,transparent:true}));
  path.renderOrder=2;
  const stops=new T.Points(new T.BufferGeometry().setFromPoints(
    route.stops.map(s=>new T.Vector3(...route.path[s.index],.022))),
    new T.PointsMaterial({color:0xd64b16,size:8,sizeAttenuation:false,depthWrite:false,transparent:true}));
  stops.renderOrder=3;
  const aim=new T.Mesh(new T.SphereGeometry(.018,20,12),new T.MeshBasicMaterial({color:0xd64b16}));
  scene.add(path,stops,aim);
  const marker=$('#robotMarker');
  let time=0,playing=false,last=0,dirty=true,mode='robot';
  const redraw=()=>{dirty=true};
  orbit.addEventListener('change',redraw);
  function frame(view){
    mode=view;
    const pad=Math.max(1,1.15/camera.aspect);
    path.material.depthTest=stops.material.depthTest=view==='robot';
    if(view==='robot'){
      orbit.target.copy(robot.root.position).add(new T.Vector3(0,0,.22));
      camera.position.copy(orbit.target).add(new T.Vector3(.98,-.57,.4).multiplyScalar(Math.min(1.8,pad)));
    }else{
      orbit.target.set(0,0,4);
      if(view==='plan')camera.position.set(0,-.01,139*pad);
      else camera.position.set(64*pad,-84*pad,73*pad);
    }
    document.querySelectorAll('[data-camera]').forEach(b=>b.classList.toggle('active',b.dataset.camera===mode));
    orbit.update();redraw();
  }
  document.querySelectorAll('[data-camera]').forEach(b=>b.onclick=()=>frame(b.dataset.camera));
  function play(on){
    playing=on;
    last=performance.now();
    $('#toggle').textContent=on?'Pause':time===motion.duration?'Replay':'Play';
  }
  function seek(t){
    time=Math.min(t,motion.duration);
    const pose=motion.sample(time),before=robot.root.position.clone();
    robot.apply(pose);
    if(mode==='robot'){
      const delta=robot.root.position.clone().sub(before);
      orbit.target.add(delta);camera.position.add(delta);
      orbit.update();
    }
    labels.forEach((el,i)=>{el.textContent=Math.round(T.MathUtils.radToDeg(robot.joints[i].rotation.z))+'°'});
    const visit=pose.visit;
    aim.visible=!!visit;
    if(visit)aim.position.fromArray(visit.aim);
    $('#phase').textContent=time===motion.duration?'Preview complete':visit?'Stop '+visit.number+' · '+pose.phase:pose.phase;
    const stop=visit&&route.stops[visit.number-1];
    $('#support').textContent=stop?'Target observed by '+stop.observedBy.map(n=>'S'+String(n).padStart(2,'0')).join(', ')+
      ' · '+stop.voxelReturns+' returns in voxel':'Filtered returns cannot establish free space.';
    $('#time').value=Math.round(time/motion.duration*10000);
    if(time===motion.duration)play(false);
    redraw();
  }
  $('#toggle').onclick=()=>{if(time===motion.duration)seek(0);play(!playing)};
  $('#restart').onclick=()=>{seek(0);play(false)};
  $('#time').oninput=e=>{seek(motion.duration*e.target.value/10000);play(false)};
  $('#jump').onchange=e=>{
    if(e.target.value){seek(Number(e.target.value));play(false);e.target.value=''}
  };
  new ResizeObserver(()=>{
    renderer.setSize(host.clientWidth,host.clientHeight,false);
    camera.aspect=host.clientWidth/Math.max(1,host.clientHeight);
    camera.updateProjectionMatrix();
    frame(mode);
  }).observe(host);
  function draw(now){
    requestAnimationFrame(draw);
    if(playing){
      seek(time+T.MathUtils.clamp((now-last)/1000,0,.15)*parseInt($('#speed').value));
      last=now;
    }
    if(!dirty)return;
    dirty=false;
    const {x,y}=camera.position;
    walls.roof.visible=walls.crane.visible=false;
    walls.east.visible=x<35;walls.west.visible=x>-35;
    walls.north.visible=y<31;walls.south.visible=y>-31;
    renderer.render(scene,camera);
    const p=robot.root.position.clone().project(camera);
    marker.hidden=mode==='robot'||Math.abs(p.z)>1||Math.abs(p.x)>1||Math.abs(p.y)>1;
    marker.style.left=(1+p.x)*50+'%';marker.style.top=(1-p.y)*50+'%';
  }
  seek(0);frame(mode);requestAnimationFrame(draw);
  $('#loading').hidden=true;
}

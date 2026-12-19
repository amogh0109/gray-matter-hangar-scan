import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {mergeGeometries} from 'three/addons/utils/BufferGeometryUtils.js';
import {cutaway} from './scene.js';
import './fixed.css';

const $=s=>document.querySelector(s);
const V=(...xyz)=>new T.Vector3(...xyz);
const num=x=>x.toLocaleString('en-US');
const pct=(k,n)=>(100*k/n).toFixed(2)+'%';
const label=id=>'S'+String(id).padStart(2,'0');

// Preserve model materials, flatten the many small SketchUp parts once.
export function instrument(gltf){
  const root=gltf.scene;
  root.rotation.x=Math.PI/2;
  root.updateMatrixWorld(true);
  const groups=new Map(), assembly=new T.Group(), tripod=new T.Group();
  tripod.name='support';
  assembly.add(tripod);
  root.traverse(o=>{
    if(!o.isMesh||o.name.includes('Ground'))return;
    const g=o.geometry.index?o.geometry.toNonIndexed():o.geometry.clone();
    g.applyMatrix4(o.matrixWorld);
    const mat=o.material;
    let isLeg=false;
    for(let parent=o;parent;parent=parent.parent)if(/Gitzo/i.test(parent.name))isLeg=true;
    const key=mat.uuid+Object.keys(g.attributes).join()+isLeg;
    if(!groups.has(key))groups.set(key,{mat,parts:[],isLeg});
    groups.get(key).parts.push(g);
  });
  for(const {parts,mat,isLeg} of groups.values()){
    mat.side=T.DoubleSide;
    (isLeg?tripod:assembly).add(new T.Mesh(mergeGeometries(parts),mat));
    parts.forEach(g=>g.dispose());
  }
  const extension=new T.Mesh(new T.CylinderGeometry(.026,.034,1,32),
    new T.MeshStandardMaterial({color:0x465967,metalness:.45,roughness:.35}));
  extension.name='extension';
  extension.rotation.x=Math.PI/2;
  extension.position.z=-.674;
  assembly.add(extension);
  return assembly;
}

export function positionScanner(station){
  const {xyz,model,pin,id}=station;
  const lift=!station.inverted&&xyz[2]>14;
  model.position.fromArray(xyz);
  model.rotation.x=station.inverted?Math.PI:0;
  model.getObjectByName('support').visible=!station.inverted;
  model.getObjectByName('support').position.z=lift?-1:0;
  const mount=model.getObjectByName('extension');
  mount.visible=lift||!!station.inverted;
  mount.scale.y=station.inverted ? .826 : 1;
  mount.position.z=station.inverted ? -.587 : -.674;
  if(pin)pin.title='Show '+label(id)+' only · XYZ '+xyz.join(', ')+' m';
}

export async function startFixed(){
  document.body.classList.add('fixed');
  document.title='Fixed LiDAR · Scan Lab';
  $('#fixedLink').textContent='Rover replay';
  $('#fixedLink').href='/';
  $('#settings').hidden=true;
  let refined=new URLSearchParams(location.search).has('dense');
  let raised=new URLSearchParams(location.search).has('raised');
  const params=new URLSearchParams(location.search);
  const bottom=params.has('bottom');
  const roof=bottom||params.has('roof');
  const mobile=params.has('mobile')&&raised&&refined&&roof&&!bottom;
  if(!bottom){
    const link=document.createElement('a');
    link.id='mobileLink';
    link.href='/?fixed&dense&raised&roof'+(mobile?'':'&mobile');
    link.textContent=mobile?'Fixed baseline':'Robot preview';
    link.className='active';
    $('#fixedLink').classList.remove('active');
    $('#fixedLink').after(link);
  }
  const allMask=bottom?1023:roof?511:255;
  const newest=bottom?'S10':'S09';
  const directory=(full,up=raised,withRoof=roof,withBottom=bottom)=>'/fixed/'+(up?'raised/':'')+(full?'refined/':'')+(withRoof?'roof/':'')+(withBottom?'bottom/':'');
  function describe(){
    const choice=Number($('#set').value);
    const count=(choice&512)?10:(choice&256)?9:8;
    $('#export').href=directory(refined,raised,count>=9,count===10)+'scan.ply';
    $('#export').download='787-faro-'+count+(raised?'-raised':'')+(refined?'-refined':'')+'.ply';
    $('#export').lastChild.textContent=' '+count+'-station PLY';
    $('#export').title='Download the complete '+count+'-station cloud in world metres';
    $('#robotName').textContent='FARO Focus Premium 350 · '+(refined?'Full resolution on detected areas':'¼ resolution');
  }
  const host=$('#scene');
  host.innerHTML=`
   <div class="heading"><small>HANGAR 01 &nbsp; / &nbsp; FIXED LIDAR</small>
   <h1>Boeing 787-10</h1><div id="robotName"></div></div>
   <div class="controls">
     <select id="height" aria-label="Catwalk scanner height"><option value="standard">Original height</option><option value="raised">Catwalk +1 m</option></select>
     <select id="pitch" aria-label="Scan resolution"><option value="base">¼ resolution</option><option value="dense">Full · targeted</option></select>
     <select id="set" aria-label="Scan stations">${bottom?'<option value="1023">All 10 stations</option><option value="511">9 · No S10</option>':roof?'<option value="511">All 9 stations</option>':''}<option value="255">${roof?'8 · Perimeter':'All 8 stations'}</option><option value="15">Floor · 4 outer</option><option value="240">Catwalk · 4 stations</option></select>
     <button id="inspect">Inspect scanner</button>
   </div>
   <div id="loading">Preparing surface map…</div>
   <div class="views">
     ${roof?'<button id="gains" aria-pressed="false" title="Show the new 3 mm hits from '+newest+'">'+newest+' gains</button>':'<button id="addRoof">+ Roof</button>'}
     <button data-angle="wide" class="active">Overview</button><button data-angle="plan">Top</button><button data-angle="belly">Underneath</button>
     <button id="showBay" aria-pressed="true">Hangar</button><button id="showRays" aria-pressed="false">Rays</button>
   </div>`;
  $('footer').innerHTML=`
    <div class="legend">
     <button class="fineBand" data-band="2"><i></i>≤ 3 mm <b id="fine">—</b></button>
     <button class="wideBand" data-band="1"><i></i>&gt; 3 to 100 mm <b id="wide">—</b></button>
     <button class="noneBand" data-band="0"><i></i>Missed &gt; 100 mm <b id="miss">—</b></button>
     <div class="total">Total ≤ 100 mm <strong id="total">—</strong></div>
    </div>
    <div class="strip"><span id="summary"></span><span id="tip">Select a pin for one scanner · Click a color to isolate it</span></div>`;
  $('#pitch').value=refined?'dense':'base';
  $('#height').value=raised?'raised':'standard';
  $('#height').disabled=$('#pitch').disabled=true;
  describe();
  const read=async(path,type,full=refined,up=raised)=>{
    const res=await fetch(directory(full,up)+path,{cache:'no-store'});
    if(!res.ok||res.headers.get('content-type')?.includes('text/html'))throw Error('Scan unavailable. See FIXED.md for the commands to generate it.');
    return res[type]();
  };
  let [hangar,plane,gltf,data,buf]=await Promise.all([
    new STLLoader().loadAsync('/models/Hangar_model.stl'),
    new STLLoader().loadAsync('/models/b787_10.stl'),
    new GLTFLoader().loadAsync('/fixed/faro.glb'),
    read('results.json','json'),mobile?null:read('map.bin','arrayBuffer')
  ]);
  const n=data.samples;
  const Masks=roof?Uint16Array:Uint8Array;
  const maskBytes=Masks.BYTES_PER_ELEMENT;
  const size=(12+2*maskBytes)*n;
  if(!mobile&&buf.byteLength!==size)throw Error('Incomplete surface map');
  const renderer=new T.WebGLRenderer({antialias:true,alpha:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,1.6));
  host.prepend(renderer.domElement);
  const scene=new T.Scene(),camera=new T.PerspectiveCamera(36,1,.015,400);
  camera.up.set(0,0,1);
  const orbit=new OrbitControls(camera,renderer.domElement);
  orbit.minDistance=.12;orbit.maxDistance=260;
  const sun=new T.DirectionalLight(0xffffff,2.05);
  sun.position.set(28,-20,62);
  scene.add(sun,new T.HemisphereLight(0xffffff,0xb1c0d0,1.8));
  const bay=new T.Group(),walls=cutaway(hangar,bay,true);
  const grid=new T.GridHelper(80,40,0x8ea3ae,0xa0b1bc);
  grid.rotation.x=Math.PI/2;grid.scale.z=.9;grid.position.z=.012;
  grid.material.transparent=true;grid.material.opacity=.36;bay.add(grid);
  const aircraft=new T.Mesh(plane,new T.MeshStandardMaterial({
    color:0x697989,roughness:.85,side:T.DoubleSide,polygonOffset:true,polygonOffsetFactor:1,polygonOffsetUnits:2
  }));
  scene.add(bay,aircraft);
  if(mobile){
    const base=instrument(gltf);
    for(const station of data.stations){
      const model=base.clone();
      positionScanner({...station,model});
      scene.add(model);
    }
    const {startMobile}=await import('./mobile.js');
    return startMobile({host,renderer,scene,camera,orbit,walls,aircraft,data});
  }
  let fine=new Masks(buf,12*n,n),wide=new Masks(buf,(12+maskBytes)*n,n);
  const geo=new T.BufferGeometry();
  geo.setAttribute('position',new T.BufferAttribute(new Float32Array(buf,0,n*3),3));
  const classes=new T.BufferAttribute(new Uint8Array(n),1);
  geo.setAttribute('band',classes);
  const material=new T.ShaderMaterial({
    uniforms:{isolate:{value:-1},scale:{value:1}},
    vertexShader:`
      attribute float band; varying float vBand; uniform float isolate,scale;
      void main(){
        vBand=band;
        vec4 p=modelViewMatrix*vec4(position,1.);
        gl_Position=projectionMatrix*p;
        if(isolate>=0. && isolate!=band || isolate<0. && band==0.) gl_Position=vec4(2.,2.,2.,1.);
        gl_PointSize=clamp(.061*scale/max(.05,-p.z),1.8,7.);
      }`,
    fragmentShader:`
      varying float vBand;
      void main(){
        if(distance(gl_PointCoord,vec2(.5))>.5)discard;
        gl_FragColor=vec4(vBand>1.5?vec3(.0,.64,.61):vBand>.5?vec3(1.,.67,.16):vec3(.25,.32,.41),1.);
      }`
  });
  const surface=new T.Points(geo,material);
  surface.renderOrder=1;scene.add(surface);
  const base=instrument(gltf);
  let mask=allMask,mode=params.has('under')?'belly':params.has('top')?'plan':'wide',current=0,showBay=true,showRays=false,dirty=true,gains=false;
  const select=$('#set');
  const stations=data.stations.map((s,i)=>{
    const model=base.clone();
    const pin=document.createElement('button');
    pin.className='pin';
    pin.textContent=label(s.id);
    positionScanner({model,pin,...s});
    pin.onclick=()=>{select.value=String(1<<i);change()};
    host.append(pin);
    select.add(new Option(label(s.id)+(s.inverted?' · Roof':i===9?' · Floor center':i<4?' · Floor':' · Catwalk'),1<<i));
    const beams=new T.LineSegments(new T.BufferGeometry().setFromPoints(
      s.lines.flatMap(p=>[model.position,V(...p)])),new T.LineBasicMaterial({color:0x0753b4,transparent:true,opacity:.19,depthWrite:false}));
    scene.add(model,beams);
    return {model,pin,beams,...s};
  });
  const redraw=()=>{dirty=true};
  orbit.addEventListener('change',redraw);
  function change(){
    mask=Number(select.value);
    describe();
    if(mask!==allMask)gains=false;
    if(roof)$('#gains').setAttribute('aria-pressed',String(gains));
    current=mask===1023?9:mask===511?8:Math.log2(mask&-mask);
    const chosen=stations.filter((s,i)=>mask&(1<<i));
    const k=[0,0,0];
    for(let j=0;j<n;j++){
      const b=(fine[j]&mask)?2:(wide[j]&mask)?1:0;
      classes.array[j]=gains?(fine[j]===(bottom?512:256)?2:0):b;k[b]++;
    }
    classes.needsUpdate=true;
    if(mask===allMask&&(k[2]!==data.hits3||n-k[0]!==data.hits100))throw Error('Mismatched coverage samples');
    for(const [i,key] of ['miss','wide','fine'].entries()){
      $('#'+key).textContent=pct(k[i],n);
      $('#'+key).parentNode.title='Isolate '+(data.area*k[i]/n).toFixed(1)+' m²';
    }
    $('#total').textContent=pct(n-k[0],n);
    const pts=chosen.reduce((a,s)=>a+s.points,0);
    const rms=Math.sqrt(chosen.reduce((a,s)=>a+s.accepted*s.rms**2,0)/chosen.reduce((a,s)=>a+s.accepted,0));
    const which=chosen.length===1?label(chosen[0].id)+' · XYZ ('+chosen[0].xyz.join(', ')+') m':chosen.length+' scanners';
    $('#summary').textContent=gains?'Teal shows new ≤3 mm hits from '+newest+' · Figures cover all '+chosen.length+' stations':which+'  ·  '+num(pts)+' returns  ·  '+rms.toFixed(2)+' mm RMS';
    $('#inspect').textContent='Inspect '+label(current+1);
    if(mode==='detail')frame('detail');
    redraw();
  }
  function frame(angle){
    mode=angle;
    const pad=Math.max(1,1.35/camera.aspect);
    orbit.target.set(0,0,5);
    if(mode==='detail'){
      const center=stations[current].model.position;
      if(current===9){
        orbit.target.copy(center).add(V(0,0,-.47));
        camera.position.copy(orbit.target).add(V(1.9,-2.15,.38));
      }else if(stations[current].inverted){
        orbit.target.copy(center).add(V(0,0,.38));
        camera.position.copy(orbit.target).add(V(1.35,-1.87,-.65));
      }else{
        const lifted=center.z>14;
        orbit.target.copy(center).add(V(0,0,lifted?-.95:-.48));
        const v=V(-center.x,-center.y,0).normalize().applyAxisAngle(V(0,0,1),.8).multiplyScalar(lifted?4.8:2.97);
        camera.position.copy(orbit.target).add(v).add(V(0,0,.74));
      }
    }else if(mode==='plan')camera.position.set(0,-.01,147*pad);
    else if(mode==='belly')camera.position.set(37*pad,-69*pad,-50*pad);
    else camera.position.set(63*pad,-86*pad,69*pad);
    document.querySelectorAll('[data-angle]').forEach(b=>b.classList.toggle('active',b.dataset.angle===mode));
    $('#inspect').classList.toggle('active',mode==='detail');
    orbit.update();redraw();
  }
  document.querySelectorAll('[data-angle]').forEach(b=>b.onclick=()=>frame(b.dataset.angle));
  document.querySelectorAll('[data-band]').forEach(b=>b.onclick=()=>{
    if(gains){gains=false;change()}
    const u=material.uniforms.isolate;
    u.value=u.value===+b.dataset.band?-1:+b.dataset.band;
    document.querySelectorAll('[data-band]').forEach(el=>el.setAttribute('aria-pressed',String(u.value===+el.dataset.band)));
    $('#tip').textContent=u.value<0?'Select a pin for one scanner · Click a color to isolate it':'One band isolated · Click the same color to show all';
    redraw();
  });
  select.onchange=change;
  if(roof){
    $('#gains').onclick=()=>{
      gains=!gains;
      select.value=String(allMask);
      material.uniforms.isolate.value=-1;
      document.querySelectorAll('[data-band]').forEach(el=>el.setAttribute('aria-pressed','false'));
      $('#tip').textContent='Select a pin for one scanner · Click a color to isolate it';
      change();
    };
  }else $('#addRoof').onclick=()=>{location.search=location.search+'&roof'};
  $('#height').disabled=$('#pitch').disabled=false;
  $('#height').onchange=$('#pitch').onchange=async ()=>{
    const next=$('#pitch').value==='dense',up=$('#height').value==='raised';
    $('#height').disabled=$('#pitch').disabled=true;
    try{
      const [record,map]=await Promise.all([read('results.json','json',next,up),read('map.bin','arrayBuffer',next,up)]);
      if(record.samples!==n||map.byteLength!==size)throw Error('Incompatible coverage map');
      data=record;
      fine=new Masks(map,12*n,n);
      wide=new Masks(map,(12+maskBytes)*n,n);
      geo.attributes.position.array.set(new Float32Array(map,0,n*3));
      geo.attributes.position.needsUpdate=true;
      stations.forEach((s,i)=>{
        Object.assign(s,record.stations[i]);
        positionScanner(s);
        s.beams.geometry.setFromPoints(s.lines.flatMap(p=>[s.model.position,V(...p)]));
        s.beams.geometry.computeBoundingSphere();
      });
      refined=next;raised=up;
      describe();change();
      history.replaceState(null,'','?fixed'+(next?'&dense':'')+(up?'&raised':'')+(roof?'&roof':'')+(bottom?'&bottom':'')+(mode==='plan'?'&top':mode==='belly'?'&under':''));
    }catch(error){
      $('#pitch').value=refined?'dense':'base';
      $('#height').value=raised?'raised':'standard';
      $('#tip').textContent=error.message;
    }finally{$('#height').disabled=$('#pitch').disabled=false}
  };
  $('#inspect').onclick=()=>frame(mode==='detail'?'wide':'detail');
  $('#showBay').onclick=()=>{showBay=!showBay;redraw()};
  $('#showRays').onclick=()=>{showRays=!showRays;redraw()};
  function resize(){
    renderer.setSize(host.clientWidth,host.clientHeight,false);
    camera.aspect=host.clientWidth/Math.max(host.clientHeight,1);
    camera.updateProjectionMatrix();
    material.uniforms.scale.value=renderer.domElement.height/(2*Math.tan(camera.fov*Math.PI/360));
    frame(mode);
  }
  new ResizeObserver(resize).observe(host);
  function draw(){
    requestAnimationFrame(draw);
    if(!dirty)return;
    dirty=false;
    const {x,y,z}=camera.position;
    const detail=mode==='detail';
    bay.visible=showBay&&z>0;
    $('#showBay').setAttribute('aria-pressed',String(bay.visible));
    $('#showRays').setAttribute('aria-pressed',String(showRays));
    for(const [name,vis] of Object.entries({east:x<35,west:x>-35,north:y<31,south:y>-31,crane:detail,roof:detail&&!!stations[current].inverted&&z<31})){
      if(walls[name])walls[name].visible=vis||detail&&name!=='roof';
    }
    stations.forEach(({pin,model,beams},i)=>{
      const active=Boolean(mask&(1<<i));
      const p=model.position.clone().project(camera);
      model.visible=active;
      beams.visible=showRays&&active;
      pin.hidden=detail||gains||p.z>1||p.z< -1||Math.abs(p.x)>1||Math.abs(p.y)>1||(i>=8&&(!active||mode==='plan'||(mode==='belly'&&i===8)));
      pin.style.left=(p.x+1)*50+'%';pin.style.top=(1-p.y)*50+'%';
      pin.setAttribute('aria-pressed',String(active));
    });
    renderer.render(scene,camera);
  }
  change();resize();draw();
  $('#loading').hidden=true;
  $('#export').hidden=false;
}

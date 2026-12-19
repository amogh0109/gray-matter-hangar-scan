import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {STLLoader} from 'three/addons/loaders/STLLoader.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {cutaway} from './scene.js';
import {instrument,positionScanner} from './fixed.js';
import './challenges.css';

const $=s=>document.querySelector(s);
const v=(...p)=>new T.Vector3(...p);
const tests={
  spool:{title:'Flanged pipe',why:'Both ends are open. Every station looks across the bore at too steep an angle to see the middle of the inner wall.',
    clip:new T.Plane(v(0,0,-1),.79),view:[.55,-.76,2.1],whole:[1.3,-.4,.77]},
  die:{title:'Deep-well die',why:'The roof scanner is offset from the three narrow wells. The lip of the center well blocks the view down to its floor.',
    clip:new T.Plane(v(0,1,0),7.03),view:[.21,-1.9,.47],whole:[.85,-1.35,1.3]},
  manifold:{title:'Elbow manifold',why:'The front port turns right inside the casting. A straight beam from outside cannot reach the far end around that corner.',
    clip:new T.Plane(v(0,0,-1),1.12),view:[-.28,-.92,2.2],whole:[.81,-1.65,.97]}
};

// These planes miss all vertices and produce simple, unnested contours.
// Fill only the material crossed by the plane, leaving the bores open.
function section(geo,plane){
  const group=new T.Group(),edges=new Map(),positions=geo.attributes.position;
  const project=p=>new T.Vector2(p.x,plane.normal.z?p.y:p.z);
  const key=p=>p.toArray().map(x=>x.toFixed(6)).join(',');
  for(let i=0;i<positions.count;i+=3){
    const tri=[0,1,2].map(j=>v().fromBufferAttribute(positions,i+j));
    const hits=[];
    tri.forEach((a,j)=>{
      const b=tri[(j+1)%3],d=plane.distanceToPoint(a),e=plane.distanceToPoint(b);
      if(d*e<0)hits.push(project(a.clone().lerp(b,d/(d-e))));
    });
    if(hits.length===2)for(const [a,b] of [hits,hits.slice().reverse()]){
      if(!edges.has(key(a)))edges.set(key(a),[]);
      edges.get(key(a)).push(b);
    }
  }
  const tile=document.createElement('canvas');
  tile.width=tile.height=64;
  const ctx=tile.getContext('2d');
  ctx.fillStyle='#fafcfc';ctx.fillRect(0,0,64,64);
  ctx.strokeStyle='#b4c4ca';ctx.lineWidth=6;
  for(const x of [-64,0,64]){
    ctx.moveTo(x,64);ctx.lineTo(x+64,0);
  }
  ctx.stroke();
  const map=new T.CanvasTexture(tile);
  map.colorSpace=T.SRGBColorSpace;
  map.wrapS=map.wrapT=T.RepeatWrapping;
  map.repeat.set(10,10);
  const fill=new T.MeshBasicMaterial({map,side:T.DoubleSide});
  const stroke=new T.LineBasicMaterial({color:0x324450});
  while(edges.size){
    let p=edges.values().next().value[0];
    const ring=[];
    do{
      const k=key(p),neighbors=edges.get(k);
      if(!neighbors||neighbors.length!==2)throw Error('Open section contour');
      edges.delete(k);
      ring.push(p);
      p=neighbors.find(q=>edges.has(key(q)));
    }while(p);
    group.add(new T.Mesh(new T.ShapeGeometry(new T.Shape(ring)),fill),
      new T.LineLoop(new T.BufferGeometry().setFromPoints(ring),stroke));
  }
  if(!plane.normal.z)group.rotation.x=Math.PI/2;
  plane.coplanarPoint(group.position);
  return group;
}
export async function startChallenge(name){
  if(!Object.hasOwn(tests,name))throw Error('Unknown test object');
  const test=tests[name],base='/challenges/'+name+'/';
  document.title=test.title+' · Scan Lab';
  document.body.classList.add('fixed','challenge');
  $('nav').innerHTML=`<a href="/?fixed&dense&raised&roof&under">787 replay</a>
    <a download href="/challenges/three-test-objects.zip">All tests ZIP</a>
    <a download class="primary" href="${base+name}.stl">Download STL</a>`;
  const host=$('#scene');
  host.innerHTML=`<div class="heading"><small>HANGAR 01 &nbsp; / &nbsp; NINE FIXED SCANNERS</small>
    <h1>${test.title}</h1><div id="robotName">Whole-object coverage within 3 mm</div>
    <strong id="percent"></strong></div>
    <div id="loading">Loading scan…</div><div id="target" hidden>Blocked</div>
    <div class="views"><button data-mode="whole">Exterior</button><button data-mode="cut">Cutaway</button>
    <button data-mode="bay">Hangar</button></div>`;
  $('footer').innerHTML=`<div class="cases">${Object.entries(tests).map(([id,item],i)=>
    `<a class="${name===id?'active':''}" href="/?test=${id}">0${i+1} &nbsp; ${item.title}</a>`).join('')}</div>
    <p>${test.why}</p><div class="key"><span>Within 3 mm</span><span>Over 3 to 100 mm</span>
    <span>Beyond 100 mm</span><span>Blocked from all 9</span></div>`;
  const loader=new STLLoader();
  async function read(file,format){
    const r=await fetch(base+file);
    if(!r.ok||r.headers.get('content-type')?.includes('text/html'))
      throw Error('Scan results unavailable. Run analysis/object_eval.py and reload.');
    return r[format]();
  }
  const [data,map,geo]=await Promise.all([read('results.json','json'),
    read('map.bin','arrayBuffer'),loader.loadAsync(base+name+'.stl')]);
  const n=data.samples;
  if(map.byteLength!==16*n||data.stations.length!==9)throw Error('Expected a nine-station coverage map');
  $('#percent').textContent=(100*data.hits3/n).toFixed(2)+'%';
  const renderer=new T.WebGLRenderer({antialias:true,alpha:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,1.75));
  renderer.localClippingEnabled=true;
  host.append(renderer.domElement);
  const scene=new T.Scene(),camera=new T.PerspectiveCamera(36,1,.015,300);
  camera.up.set(0,0,1);
  const controls=new OrbitControls(camera,renderer.domElement);
  controls.minDistance=.15;
  controls.maxDistance=170;
  const sun=new T.DirectionalLight(0xffffff,1.65);
  sun.position.set(4,-6,10);
  scene.add(sun,new T.HemisphereLight(0xffffff,0xadbccc,1.95));
  const solid=new T.Mesh(geo,new T.MeshStandardMaterial({color:0x8493a2,side:T.DoubleSide,
    polygonOffset:true,polygonOffsetFactor:1,polygonOffsetUnits:2}));
  const edges=new T.LineSegments(new T.EdgesGeometry(geo,25),new T.LineBasicMaterial({color:0x354957}));
  const fine=new Uint16Array(map,12*n,n),wide=new Uint16Array(map,14*n,n);
  const colors=new Float32Array(n*3),palette=['#00978d','#eb9b32','#8493a2'].map(c=>new T.Color(c));
  for(let i=0;i<n;i++)palette[fine[i]?0:wide[i]?1:2].toArray(colors,i*3);
  const surface=new T.BufferGeometry();
  surface.setAttribute('position',new T.BufferAttribute(new Float32Array(map,0,3*n),3));
  surface.setAttribute('color',new T.BufferAttribute(colors,3));
  const points=new T.Points(surface,new T.PointsMaterial({vertexColors:true,size:2,sizeAttenuation:false}));
  const witness=v(...data.proof.witness);
  const dot=new T.Mesh(new T.SphereGeometry(.039,24,16),new T.MeshBasicMaterial({color:0xd52b51}));
  dot.position.copy(witness);
  const cap=section(geo,test.clip);
  scene.add(solid,edges,points,dot,cap);
  const bay=new T.Group(),pins=[];
  scene.add(bay);
  let walls,mode='cut',pending;
  function render(){
    const {x,y,z}=camera.position;
    if(walls && bay.visible){
      for(const [key,visible] of Object.entries({east:x<35,west:x>-35,north:y<31,south:y>-31,roof:false,crane:false,floor:z>0}))
        if(walls[key])walls[key].visible=visible;
    }
    for(const {label,position,show} of pins){
      const p=position.clone().project(camera);
      label.hidden=mode!==show || Math.abs(p.z)>1 || Math.abs(p.x)>.94 || Math.abs(p.y)>.92;
      label.style.left=(p.x+1)*50+'%';
      label.style.top=(1-p.y)*50+'%';
    }
    renderer.render(scene,camera);
  }
  pins.push({label:$('#target'),position:witness,show:'cut'});
  async function loadBay(){
    const [hangar,gltf]=await Promise.all([loader.loadAsync('/models/Hangar_model.stl'),
      new GLTFLoader().loadAsync('/fixed/faro.glb')]);
    walls=cutaway(hangar,bay,true);
    const template=instrument(gltf);
    for(const s of data.stations){
      const model=template.clone(),pin=document.createElement('span');
      positionScanner({...s,model,pin});
      pin.className='pin';
      pin.textContent='S'+String(s.id).padStart(2,'0');
      host.append(pin);
      pins.push({label:pin,position:model.position,show:'bay'});
      bay.add(model);
    }
    render();
  }
  geo.computeBoundingBox();
  const center=geo.boundingBox.getCenter(v());
  function frame(next){
    mode=next;
    const cut=mode==='cut',overview=mode==='bay';
    bay.visible=overview;
    cap.visible=dot.visible=cut;
    if(overview&&!pending)pending=loadBay().catch(err=>{
      $('#loading').hidden=false;$('#loading').textContent=err.message;
    });
    for(const obj of [solid,edges,points]){
      obj.material.clippingPlanes=cut?[test.clip]:[];
      obj.material.needsUpdate=true;
    }
    host.querySelectorAll('[data-mode]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.mode===mode)));
    controls.target.copy(overview?v(0,0,6):center);
    const direction=overview?v(.85,-1.3,1.15):v(...(cut?test.view:test.whole));
    const extent=overview?134:cut&&name==='spool'?6.2:7.6;
    camera.position.copy(controls.target).addScaledVector(direction.normalize(),extent/Math.min(1,camera.aspect*.82));
    controls.update();
    render();
  }
  host.querySelectorAll('[data-mode]').forEach(b=>b.onclick=()=>frame(b.dataset.mode));
  controls.addEventListener('change',render);
  new ResizeObserver(()=>{
    renderer.setSize(host.clientWidth,host.clientHeight,false);
    camera.aspect=host.clientWidth/Math.max(1,host.clientHeight);
    camera.updateProjectionMatrix();
    frame(mode);
  }).observe(host);
  $('#loading').hidden=true;
}

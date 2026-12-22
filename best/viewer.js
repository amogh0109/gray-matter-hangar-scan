import * as THREE from 'three';
import {OrbitControls} from './OrbitControls.js';
import {enableDetail} from './detail.js';

const byId = id => document.getElementById(id);
const n = value => Number(value).toLocaleString('en-US');
const percent = value => value.toFixed(4) + '%';
const data = await fetch('result.json').then(r => r.json());
const coverage = data.assessment.coverage;
byId('primary').textContent = percent(coverage['3mm'].percent);
byId('secondary').textContent = percent(coverage['100mm'].percent);
byId('bar').style.width = coverage['3mm'].percent + '%';
byId('rows').textContent = n(data.assessment.points.total);
byId('rms').textContent = data.assessment.points.rms_point_to_mesh_mm.toFixed(4) + ' mm';
byId('fixed-rows').textContent = n(data.fixed_rows);
byId('wrist-rows').textContent = n(data.wrist_rows);
byId('assessment-count').textContent = n(data.assessment.samples);
byId('interval').textContent = coverage['3mm'].wilson_95_percent.map(percent).join(' – ');
byId('file-size').textContent = (data.full_ply_bytes / 1e9).toFixed(2) + ' GB';
byId('digest').textContent = data.full_ply_sha256;
byId('preview-count').textContent = '· ' + n(data.preview_fixed + data.preview_wrist) + ' points';
byId('full-download').addEventListener('click',async event=>{
  event.preventDefault();
  const note = byId('download-note');
  note.textContent = 'Connecting to the complete scan file…';
  try {
    const response = await fetch('../backend.json?t='+Date.now(),{cache:'no-store'});
    const config = await response.json();
    const url = new URL(config.origin);
    if (!response.ok || url.protocol!=='https:' || !(url.hostname.endsWith('.trycloudflare.com')||/^[a-f0-9]{14}\.app\.lhr\.life$/.test(url.hostname)) || url.pathname!=='/') throw Error('Unavailable');
    note.textContent = 'The full scan is 21.55 GB. Your browser will start the download.';
    location.href = url.origin+'/best-full.ply';
  } catch (_) {
    note.textContent = 'The full scan download is temporarily unavailable. The preview is still ready to download.';
  }
});

try {
  const host = byId('viewport');
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0a1420);
  const camera = new THREE.PerspectiveCamera(42, 1, .1, 1000);
  camera.up.set(0,0,1);
  const renderer = new THREE.WebGLRenderer({antialias:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,1.6));
  host.prepend(renderer.domElement);
  const orbit = new OrbitControls(camera,renderer.domElement);
  orbit.enableDamping = true;
  const cloud = new THREE.Group();
  scene.add(cloud);
  const sources = [
    {id:'fixed', file:'fixed.xyz', count:data.preview_fixed, color:0x73e6e7},
    {id:'wrist', file:'wrist.xyz', count:data.preview_wrist, color:0xe6b1ff}
  ];
  const bounds = new THREE.Box3();
  for (const source of sources) {
    const response = await fetch(source.file);
    if (!response.ok) throw Error('Measured sample unavailable');
    const xyz = new Float32Array(await response.arrayBuffer());
    if (xyz.length !== source.count * 3) throw Error('Unexpected sample length');
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position',new THREE.BufferAttribute(xyz,3));
    geometry.computeBoundingBox();
    bounds.union(geometry.boundingBox);
    const points = new THREE.Points(geometry,new THREE.PointsMaterial({color:source.color,size:1.5,sizeAttenuation:false}));
    source.points = points;
    cloud.add(points);
    const toggle = byId(source.id);
    toggle.onclick = () => {
      points.visible = !points.visible;
      toggle.setAttribute('aria-pressed',String(points.visible));
    };
  }
  const center = bounds.getCenter(new THREE.Vector3());
  const size = bounds.getSize(new THREE.Vector3());
  const diameter = Math.max(size.x,size.y,size.z);
  orbit.target.copy(center);
  orbit.minDistance = 1;
  orbit.maxDistance = 6*diameter;
  const grid = new THREE.GridHelper(Math.ceil(diameter/10)*10,20,0x436173,0x223748);
  grid.rotation.x = Math.PI/2;
  grid.position.set(center.x,center.y,bounds.min.z-.4);
  scene.add(grid);
  function setView(name) {
    const f = diameter / 2 / Math.tan(camera.fov * Math.PI / 360) * Math.max(1.13,1.13/camera.aspect);
    const direction = name === 'top' ? [0,-.001,1] : name === 'side' ? [0,-1,.05] : [1,-1.1,.8];
    camera.position.copy(center).add(new THREE.Vector3(...direction).normalize().multiplyScalar(f));
    orbit.target.copy(center);
    orbit.update();
    document.querySelectorAll('[data-view]').forEach(button=>button.setAttribute('aria-pressed',String(button.dataset.view===name)));
  }
  function resize(){
    camera.aspect = host.clientWidth/Math.max(host.clientHeight,1);
    camera.updateProjectionMatrix();
    renderer.setSize(host.clientWidth,host.clientHeight,false);
  }
  new ResizeObserver(resize).observe(host);
  resize();
  setView('perspective');
  document.querySelectorAll('[data-view]').forEach(button=>button.onclick=()=>setView(button.dataset.view));
  byId('point-size').oninput = event => {
    for (const source of sources) source.points.material.size = Number(event.target.value);
  };
  const baseline = data.preview_fixed+data.preview_wrist;
  enableDetail({host,camera,orbit,cloud,sources,diameter,baseline,archiveHash:data.full_ply_sha256});
  byId('sample-label').textContent = n(baseline) + ' overview points';
  byId('preview-note').textContent = 'Zoom in or double-click a part of the aircraft to load more captured points. Scores use the complete scan.';
  renderer.setAnimationLoop(()=>{orbit.update();renderer.render(scene,camera);});
} catch (error) {
  byId('sample-label').textContent = 'Interactive preview unavailable in this browser';
  byId('preview-note').textContent = 'The measured preview PLY and verification metrics are available for download.';
}

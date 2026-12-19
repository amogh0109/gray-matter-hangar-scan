import * as THREE from 'three';
import {OrbitControls} from './OrbitControls.js';
import {STLLoader} from './STLLoader.js';
import {connectRover} from './rover.js';

const byId = id => document.getElementById(id);
const number = value => Number(value).toLocaleString();
const stationName = id => 'S' + String(id).padStart(2, '0');
const path = location.pathname.split('/');
byId('stable').href = 'https://amogh0109.github.io/gray-matter-hangar-scan/#' + path[2] + '/job/' + path[4];
const stations = new Map();
const samples = new Set();
let selected, state, sampleRows = 0, refreshing = false;
let scene, camera, renderer, controls, pointsGroup, stationGroup, fovGroup, model;
let graphics = false;

function setButton(id, pressed) {
  byId(id).setAttribute('aria-pressed', String(pressed));
}

function initializeView() {
  const viewport = byId('viewport');
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0c131d);
  camera = new THREE.PerspectiveCamera(42, 1, 0.1, 800);
  camera.up.set(0, 0, 1);
  renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.6));
  viewport.prepend(renderer.domElement);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.minDistance = 5;
  controls.maxDistance = 240;
  const grid = new THREE.GridHelper(100, 25, 0x3b5365, 0x253646);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = -0.08;
  scene.add(grid);
  scene.add(new THREE.HemisphereLight(0xe2f3ff, 0x3c4e62, 2));
  const light = new THREE.DirectionalLight(0xd5edff, 2);
  light.position.set(20, -20, 40);
  scene.add(light);
  pointsGroup = new THREE.Group();
  stationGroup = new THREE.Group();
  fovGroup = new THREE.Group();
  fovGroup.visible = false;
  scene.add(pointsGroup, stationGroup, fovGroup);
  function resize() {
    camera.aspect = viewport.clientWidth / Math.max(1, viewport.clientHeight);
    camera.updateProjectionMatrix();
    renderer.setSize(viewport.clientWidth, viewport.clientHeight, false);
  }
  new ResizeObserver(resize).observe(viewport);
  resize();
  view(false);
  graphics = true;
  new STLLoader().load(new URL('./hangar.stl', import.meta.url).href, geometry => {
    const material = new THREE.MeshBasicMaterial({color: 0x4b718b, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false});
    const shell = new THREE.Mesh(geometry, material);
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geometry, 20), new THREE.LineBasicMaterial({color: 0x62809a, transparent: true, opacity: 0.42}));
    scene.add(shell, edges);
    byId('hud').textContent = 'Hangar view · metres';
  }, undefined, () => { byId('hud').textContent = 'Hangar mesh unavailable · measured data remains live'; });
  fetch(new URL('./p40.bin', import.meta.url)).then(r => {
    if (!r.ok) throw Error('Station model unavailable');
    return r.arrayBuffer();
  }).then(buffer => {
    const length = new DataView(buffer).getUint32(0, true);
    const parts = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 4, length)));
    model = new THREE.Group();
    let offset = 4 + length;
    for (const [, rgb, pivot, count] of parts) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(buffer, offset, count * 3), 3));
      geo.computeVertexNormals();
      const material = new THREE.MeshStandardMaterial({color: new THREE.Color(...rgb.map(v => v / 255)), roughness: 0.8});
      const mesh = new THREE.Mesh(geo, material);
      mesh.position.fromArray(pivot);
      model.add(mesh);
      offset += count * 12;
    }
    for (const station of stations.values()) addModel(station);
  }).catch(() => {});
  let press;
  renderer.domElement.addEventListener('pointerdown', e => { press = [e.clientX, e.clientY]; });
  renderer.domElement.addEventListener('pointerup', e => {
    if (!press || Math.hypot(e.clientX - press[0], e.clientY - press[1]) > 5 || !stationGroup.visible) return;
    const bounds = renderer.domElement.getBoundingClientRect();
    const cursor = new THREE.Vector2((e.clientX - bounds.left) / bounds.width * 2 - 1, -(e.clientY - bounds.top) / bounds.height * 2 + 1);
    const ray = new THREE.Raycaster();
    ray.setFromCamera(cursor, camera);
    const hit = ray.intersectObjects([...stations.values()].map(s => s.marker), false)[0];
    if (hit) select(hit.object.userData.station);
  });
  renderer.setAnimationLoop(() => { controls.update(); renderer.render(scene, camera); });
}

function view(top) {
  if (!camera) return;
  controls.target.set(0, 0, 2);
  camera.position.set(...(top ? [0, -0.01, 135] : [82, -100, 87]));
  controls.update();
  setButton('overview', !top);
  setButton('top', top);
}

function addModel(station) {
  if (!model || !station.group || station.model) return;
  station.model = model.clone();
  if (station.inverted) station.model.rotation.x = Math.PI;
  station.group.add(station.model);
}

function addStation(source) {
  const station = {...source, captures: []};
  const button = document.createElement('button');
  button.textContent = stationName(source.id);
  button.setAttribute('aria-label', 'Inspect station ' + stationName(source.id));
  button.addEventListener('click', () => select(source.id));
  byId('stations').append(button);
  station.button = button;
  if (graphics) {
    station.group = new THREE.Group();
    station.group.position.fromArray(source.xyz);
    station.marker = new THREE.Mesh(new THREE.SphereGeometry(0.7, 12, 8), new THREE.MeshBasicMaterial({color: 0x7f92a8}));
    station.marker.userData.station = source.id;
    station.group.add(station.marker);
    stationGroup.add(station.group);
    addModel(station);
  }
  stations.set(source.id, station);
}

function updateFov(station) {
  if (!graphics) return;
  for (const object of [...fovGroup.children]) {
    fovGroup.remove(object);
    object.geometry.dispose();
    object.material.dispose();
  }
  if (!station) return;
  const radius = 9;
  const lines = [];
  function arc(azimuth, elevation) {
    let last;
    for (let i = 0; i <= 40; i++) {
      const a = azimuth(i), e = elevation(i);
      const point = [radius * Math.cos(a) * Math.cos(e), radius * Math.sin(a) * Math.cos(e), radius * Math.sin(e)];
      if (last) lines.push(...last, ...point);
      last = point;
    }
  }
  for (const e of [-55, 0]) arc(i => i / 40 * Math.PI * 2, () => e * Math.PI / 180);
  for (let a = 0; a < 8; a++) arc(() => a * Math.PI / 4, i => (-55 + 145 * i / 40) * Math.PI / 180);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(lines, 3));
  const guide = new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({color: 0x70dce6, opacity: 0.65, transparent: true}));
  guide.position.fromArray(station.xyz);
  if (station.inverted) guide.rotation.x = Math.PI;
  fovGroup.add(guide);
}

function select(id) {
  selected = id;
  for (const station of stations.values()) {
    const active = station.id === id;
    station.button.classList.toggle('selected', active);
    station.button.setAttribute('aria-pressed', String(active));
    if (station.marker) station.marker.scale.setScalar(active ? 1.45 : 1);
  }
  const station = stations.get(id);
  if (!station) return;
  const info = byId('station-info');
  info.replaceChildren();
  const title = document.createElement('strong');
  title.textContent = stationName(id) + ' · Leica P40';
  info.append(title, document.createElement('br'), 'Scanner location ' + station.xyz.map(x => x.toFixed(2)).join(', ') + ' m');
  for (let pass = 0; pass < 2; pass++) {
    const capture = station.captures.find(c => c.pass === pass);
    info.append(document.createElement('br'), 'Pass ' + (pass + 1) + ' · ' + (capture ? number(capture.points) + ' measured points' + (capture.fit_accepted === false ? ' · alignment rejected' : '') : 'Waiting for scan'));
  }
  updateFov(station);
}

async function loadSample(capture) {
  if (samples.has(capture.key)) return;
  try {
    const response = await fetch('sample/' + capture.pass + '/' + capture.id, {cache:'no-store'});
    if (response.status !== 200) return;
    const positions = new Float32Array(await response.arrayBuffer());
    samples.add(capture.key);
    sampleRows += positions.length / 3;
    if (graphics && positions.length) {
      const geometry = new THREE.BufferGeometry();
      geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
      const material = new THREE.PointsMaterial({color: capture.pass === 0 ? 0x58cbf8 : 0x83e8ba, size: 1.65, sizeAttenuation:false});
      pointsGroup.add(new THREE.Points(geometry, material));
    }
    byId('sample-count').textContent = number(sampleRows);
  } catch (_) { /* A later refresh retries a transient request failure. */ }
}

const stages = ['preparing', 'survey1', 'survey2', 'adaptive', 'rover', 'complete'];
const labels = ['Preparing', 'Fixed scan 1', 'Fixed scan 2', 'Follow-up scans', 'Rover scanning', 'Complete'];
function render(data) {
  state = data;
  for (const source of data.stations) if (!stations.has(source.id)) addStation(source);
  for (const station of stations.values()) {
    station.captures = data.captures.filter(c => c.id === station.id);
    const count = station.captures.length;
    station.button.textContent = stationName(station.id) + ' · ' + count + '/2';
    station.button.classList.toggle('done', count === 2);
    station.button.classList.toggle('first', count === 1);
    if (station.marker) station.marker.material.color.setHex(count === 2 ? 0x73d9ad : count ? 0x70dce6 : 0x7f92a8);
  }
  if (selected === undefined && data.stations.length) selected = data.stations[0].id;
  select(selected);
  byId('scan-count').textContent = data.captures.length + ' / 30';
  byId('rows').textContent = number(data.native_rows);
  byId('sample-count').textContent = sampleRows ? number(sampleRows) : data.captures.length ? 'Loading…' : '0';
  byId('status-badge').textContent = data.status.charAt(0).toUpperCase() + data.status.slice(1);
  byId('status-badge').style.color = data.phase === 'stopped' ? 'var(--red)' : '';
  const messages = {queued:'Your scan is waiting for the previous job to finish. Save your job link to check back later.',preparing:'Preparing the 3D scanning environment.',survey1:'The fixed scanners are capturing the object from different angles.',
    survey2:'The fixed scanners are repeating their scan.',adaptive:'The system is scanning areas that need more detail.',
    rover:'The rover is scanning areas that need a closer look.',complete:'The complete scan is ready to explore and download.'};
  byId('status-message').textContent = messages[data.phase] || data.message;
  const stageIndex = stages.indexOf(data.phase);
  byId('phase-tag').textContent = data.phase === 'queued' ? 'Waiting' : stageIndex < 0 ? 'Stopped' : labels[stageIndex];
  const progress = byId('phase-progress');
  if (data.follow_up && data.phase==='adaptive') {
    progress.textContent = 'Checking possible follow-up locations · '+number(data.follow_up.checked)+' of '+number(data.follow_up.total);
    progress.hidden = false;
  } else if (data.phase==='queued') {
    progress.textContent = 'Scans run one at a time. Your job will start automatically.';
    progress.hidden = false;
  } else progress.hidden = true;
  document.querySelectorAll('#timeline li').forEach((item, i) => {
    item.classList.toggle('done', i < stageIndex || data.phase === 'complete');
    item.classList.toggle('active', i === stageIndex);
    item.classList.toggle('stopped', data.phase === 'stopped');
  });
  byId('log').textContent = data.recent.join('\n') || 'No progress messages yet.';
  if (data.status === 'complete' && data.summary) {
    for (const id of ['replay', 'ply', 'report', 'motion']) {
      byId(id).setAttribute('aria-disabled', 'false');
      byId(id).removeAttribute('tabindex');
    }
    byId('out-note').textContent = data.summary.points ? number(data.summary.points) + ' points in the complete scan' : 'Complete scan available';
  } else if (data.phase === 'stopped') {
    byId('out-note').textContent = 'The scan stopped before its final file was saved.';
  }
  byId('connection').textContent = 'Live connection · Last updated ' + new Date().toLocaleTimeString();
}

async function refresh() {
  if (refreshing) return;
  refreshing = true;
  try {
    const response = await fetch('live.json', {cache:'no-store'});
    if (!response.ok) throw Error('Status unavailable');
    const data = await response.json();
    render(data);
    const pending = data.captures.filter(c => !samples.has(c.key));
    for (let i = 0; i < pending.length; i += 4) await Promise.all(pending.slice(i, i+4).map(loadSample));
  } catch (_) {
    byId('connection').textContent = 'Connection interrupted · Retrying automatically.';
  } finally {
    refreshing = false;
    setTimeout(refresh, 6000);
  }
}

try { initializeView(); } catch (_) {
  graphics = false;
  byId('hud').textContent = 'WebGL unavailable in this browser';
  byId('view-note').textContent = 'Live capture counts, station details and technical logs remain available.';
}
byId('overview').onclick = () => view(false);
byId('top').onclick = () => view(true);
for (const [id, getGroup] of [['points', () => pointsGroup], ['fixture', () => stationGroup], ['fov', () => fovGroup]]) {
  byId(id).onclick = () => {
    const group = getGroup();
    if (!group) return;
    group.visible = !group.visible;
    setButton(id, group.visible);
    if (id === 'fov') byId('view-mode').textContent = group.visible ? 'Nominal selected FOV · display guide' : 'Orbit · Zoom · Pan';
  };
}
refresh();
connectRover(graphics ? scene : null, controls, camera, pointsGroup);
for (const id of ['replay','ply','report','motion']) {
  const link=byId(id);
  link.addEventListener('click',event=>{
    if(link.getAttribute('aria-disabled')==='true') event.preventDefault();
  });
}

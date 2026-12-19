import * as THREE from 'three';

const sizes = [0.125,.25,.5,1,1.5,3,6,12,24,32];
const number = value => Number(value).toLocaleString('en-US');

export function enableDetail({host,camera,orbit,cloud,sources,diameter,baseline,archiveHash}) {
  const label = document.getElementById('sample-label');
  const note = document.getElementById('preview-note');
  const detail = new THREE.Group();
  cloud.add(detail);
  orbit.zoomToCursor = true;
  orbit.minDistance = .15;
  let debounce, controller, previous, origin, originTime = 0, generation = 0;
  let shown = [];

  function dispose() {
    for (const points of shown) {
      detail.remove(points);
      points.geometry.dispose();
      points.material.dispose();
    }
    shown = [];
  }

  function region() {
    const distance = camera.position.distanceTo(orbit.target);
    const span = distance*Math.tan(camera.fov*Math.PI/360)*Math.max(1,camera.aspect)*1.2;
    if (span>32 || distance>diameter*1.12) return null;
    const radius = sizes.find(size=>size>=span) || sizes[sizes.length-1];
    const step = radius/4;
    const center = orbit.target.toArray().map(v=>Math.round(v/step)*step);
    return {center,radius,key:[...center,radius].join(',')};
  }

  async function gateway(signal) {
    if (origin && Date.now()-originTime<120000) return origin;
    const response = await fetch('../backend.json?t='+Date.now(),{signal,cache:'no-store'});
    if (!response.ok) throw Error('Detail service unavailable');
    const config = await response.json();
    const endpoint = new URL(config.origin);
    if (endpoint.protocol!=='https:' || !endpoint.hostname.endsWith('.trycloudflare.com') || endpoint.pathname!=='/') throw Error('Invalid detail service');
    origin = endpoint.origin;
    originTime = Date.now();
    return origin;
  }

  async function request(view,native,signal) {
    const endpoint = await gateway(signal);
    const q = new URLSearchParams({x:view.center[0],y:view.center[1],z:view.center[2],r:view.radius,native:native?'1':'0'});
    const response = await fetch(endpoint+'/best-detail?'+q,{signal});
    if (!response.ok) throw Error(response.status===429?'busy':'unavailable');
    const packet = await response.arrayBuffer();
    const size = new DataView(packet).getUint32(0,true);
    if (size<1 || size>4096 || 4+size>packet.byteLength || size%4) throw Error('Invalid detail data');
    const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(packet,4,size)));
    if (meta.source_sha256!==archiveHash || !Array.isArray(meta.shown_rows) || meta.shown_rows.length!==2) throw Error('Invalid detail provenance');
    const count = meta.shown_rows.reduce((a,b)=>a+b,0);
    if (!Number.isInteger(count) || count<0 || count>450000 || packet.byteLength!==4+size+count*12) throw Error('Unexpected detail length');
    return {meta,packet,offset:4+size};
  }

  function render(result) {
    const {meta,packet} = result;
    let offset = result.offset;
    dispose();
    for (let i=0;i<2;i++) {
      const source = sources[i], count = meta.shown_rows[i];
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position',new THREE.BufferAttribute(new Float32Array(packet,offset,count*3),3));
      offset += count*12;
      const points = new THREE.Points(geo,new THREE.PointsMaterial({color:source.color,size:source.points.material.size,sizeAttenuation:false}));
      points.visible = source.points.visible;
      detail.add(points);
      shown.push(points);
    }
    const count = meta.shown_rows.reduce((a,b)=>a+b,0);
    label.textContent = number(baseline)+' overview + '+number(count)+' detail points';
    if (meta.all_region_rows) {
      note.textContent = 'Showing every captured point in this small area, plus the overview of the rest of the scan.';
    } else if (meta.mode==='native-region' || meta.mode==='native-block-sample') {
      note.textContent = 'Showing a denser selection of original measurements in this area. Zoom closer to explore even smaller details.';
    } else {
      note.textContent = 'Showing extra captured points around this view. Zoom closer for a more detailed look.';
    }
  }

  async function update() {
    const view = region();
    if (!view) {
      if (previous!==null) {
        previous = null;
        generation++;
        controller?.abort();
        dispose();
        label.textContent = number(baseline)+' overview points';
        note.textContent = 'Zoom in or double-click a part of the aircraft to load more captured points. Scores use the complete scan.';
      }
      return;
    }
    if (previous===view.key) return;
    previous = view.key;
    const ticket = ++generation;
    controller?.abort();
    controller = new AbortController();
    const signal = controller.signal;
    note.textContent = 'Loading more captured points for this area…';
    try {
      const dense = await request(view,false,signal);
      if (ticket!==generation) return;
      render(dense);
      if (view.radius<=1.5) {
        note.textContent = 'Loading original measurements for a closer look…';
        const native = await request(view,true,signal);
        if (ticket!==generation) return;
        render(native);
      }
    } catch (error) {
      if (ticket!==generation || signal.aborted) return;
      if (error.message==='busy') {
        previous=undefined;
        note.textContent = 'Detail service is busy. Retrying shortly…';
        debounce=setTimeout(update,1600);
      } else {
        previous=undefined;
        origin=undefined;
        note.textContent = 'The detailed scan is temporarily unavailable. The overview remains ready to explore.';
        debounce=setTimeout(update,8000);
      }
    }
  }

  orbit.addEventListener('change',()=>{
    clearTimeout(debounce);
    debounce=setTimeout(update,350);
  });
  for (const source of sources) {
    document.getElementById(source.id).addEventListener('click',()=>{
      const index = sources.indexOf(source);
      if (shown[index]) shown[index].visible=source.points.visible;
    });
  }
  document.getElementById('point-size').addEventListener('input',event=>{
    for(const points of shown) points.material.size=Number(event.target.value);
  });
  const ray = new THREE.Raycaster();
  host.addEventListener('dblclick',event=>{
    const bounds=host.getBoundingClientRect();
    ray.params.Points.threshold=Math.max(.015,Math.min(.75,camera.position.distanceTo(orbit.target)*.009));
    ray.setFromCamera(new THREE.Vector2((event.clientX-bounds.left)/bounds.width*2-1,
      -(event.clientY-bounds.top)/bounds.height*2+1),camera);
    const objects=[...sources.map(s=>s.points),...shown].filter(o=>o.visible);
    const hit=ray.intersectObjects(objects,false)[0];
    if (!hit) return;
    const direction=camera.position.clone().sub(orbit.target).normalize();
    const distance=Math.max(.15,camera.position.distanceTo(orbit.target)*.42);
    const pos=hit.object.geometry.attributes.position;
    orbit.target.set(pos.getX(hit.index),pos.getY(hit.index),pos.getZ(hit.index));
    camera.position.copy(orbit.target).addScaledVector(direction,distance);
    orbit.update();
  });
  update();
}

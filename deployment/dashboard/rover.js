import * as THREE from 'three';

export function connectRover(scene, controls, camera, fixedPoints) {
  const status = document.getElementById('rover-status');
  const tally = document.getElementById('rover-count');
  const follow = document.getElementById('rover-follow');
  const toggle = document.getElementById('rover-toggle');
  follow.disabled = true;
  const group = new THREE.Group();
  const wristPoints = new THREE.Group();
  const robot = new THREE.Group();
  const guide = new THREE.Group();
  group.add(robot, guide);
  if (scene) {
    scene.add(group);
    fixedPoints.add(wristPoints);
  }
  const marker = new THREE.Mesh(new THREE.SphereGeometry(0.19, 16, 10), new THREE.MeshBasicMaterial({color: 0xffb063}));
  const lines = new THREE.BufferGeometry();
  const halfWidth = Math.tan(33.91 * Math.PI / 360);
  const halfHeight = Math.tan(28.62 * Math.PI / 360);
  const corners = [[-halfWidth,-halfHeight,1],[halfWidth,-halfHeight,1],[halfWidth,halfHeight,1],[-halfWidth,halfHeight,1]];
  const segments = [];
  for (let i = 0; i < 4; i++) {
    segments.push(0,0,0,...corners[i].map(v=>v*2.7),...corners[i].map(v=>v*2.7),...corners[(i+1)%4].map(v=>v*2.7));
  }
  lines.setAttribute('position', new THREE.Float32BufferAttribute(segments, 3));
  guide.add(marker, new THREE.LineSegments(lines, new THREE.LineBasicMaterial({color: 0xffb063, transparent:true, opacity:.85})));
  guide.matrixAutoUpdate = false;
  guide.visible = false;
  robot.visible = false;
  const seen = new Set();
  let meshes, meshPromise, lastPose = -1, current, queue = [], mode, lastFrame;
  let lastAdvance = 0;
  const format = n => Number(n).toLocaleString();

  function placeGuide(matrix) {
    if (!scene || !matrix) return;
    guide.matrix.set(...matrix.flat());
    guide.matrixWorldNeedsUpdate = true;
    guide.visible = true;
  }

  async function loadGeometry() {
    if (!meshPromise) {
      meshPromise = fetch(new URL('./rover.bin', import.meta.url)).then(async r => {
        if (!r.ok) throw Error('Rover model unavailable');
        const buffer = await r.arrayBuffer();
        const length = new DataView(buffer).getUint32(0,true);
        const meta = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,4,length)));
        let offset = 4 + length;
        meshes = meta.map(([,rgb,count]) => {
          const geometry = new THREE.BufferGeometry();
          geometry.setAttribute('position',new THREE.BufferAttribute(new Float32Array(buffer,offset,count*3),3));
          geometry.computeVertexNormals();
          offset += count*12;
          const part = new THREE.Mesh(geometry,new THREE.MeshStandardMaterial({color:new THREE.Color(...rgb.map(v=>v/255)),roughness:.8}));
          part.matrixAutoUpdate = false;
          robot.add(part);
          return part;
        });
      }).catch(() => {meshPromise = undefined; meshes = undefined;});
    }
    await meshPromise;
  }

  function applyPose(pose) {
    if (!meshes || meshes.length !== pose.matrices.length) return;
    for (let i=0;i<meshes.length;i++) {
      meshes[i].matrix.set(...pose.matrices[i],0,0,0,1);
      meshes[i].matrixWorldNeedsUpdate = true;
    }
    robot.visible = true;
    current = pose;
    follow.disabled = false;
    placeGuide(pose.optical);
    if (follow.getAttribute('aria-pressed') === 'true') {
      const old = controls.target.clone();
      controls.target.set(pose.xy[0],pose.xy[1],1);
      camera.position.add(controls.target.clone().sub(old));
    }
  }

  function animate(now) {
    if (meshes && queue.length && now - lastAdvance >= 100) {
      applyPose(queue.shift());
      lastAdvance = now;
    }
    requestAnimationFrame(animate);
  }
  if (scene) requestAnimationFrame(animate);

  async function addWrist(frame) {
    if (!frame.accepted || seen.has(frame.id)) return;
    try {
      const response = await fetch('wrist/' + frame.id, {cache:'no-store'});
      if (!response.ok) return;
      const coords = new Float32Array(await response.arrayBuffer());
      if (!scene) return;
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position',new THREE.BufferAttribute(coords,3));
      const material = new THREE.PointsMaterial({color:0xf3b2ff,size:2.5,sizeAttenuation:false});
      wristPoints.add(new THREE.Points(geo,material));
      seen.add(frame.id);
    } catch (_) { /* Retry sealed exposures on the next poll. */ }
  }

  async function refresh() {
    try {
      const response = await fetch('rover.json',{cache:'no-store'});
      if (!response.ok) throw Error('Rover telemetry unavailable');
      const data = await response.json();
      const frames = data.frames;
      const accepted = frames.filter(f=>f.accepted);
      tally.textContent = accepted.length + ' successful scans out of ' + frames.length + ' attempts · ' +
        format(accepted.reduce((n,f)=>n+f.points,0)) + ' points added';
      if (data.poses.length) {
        mode = data.source;
        if (scene) {
          await loadGeometry();
          const fresh = data.poses.filter(p=>p.t>lastPose);
          if (fresh.length) {
            queue = mode === 'sealed replay' ? [fresh[fresh.length-1]] : fresh;
            lastPose = fresh[fresh.length-1].t;
          }
        }
        const latest = data.poses[data.poses.length-1];
        const names={drive:'Driving',arm:'Moving its arm',hold:'Holding still',stow:'Preparing to move'};
        status.textContent = (mode === 'sealed replay' ? 'Last recorded rover position' : 'Rover · ' + (names[latest.mode] || latest.mode)) + ' · ' + latest.t.toFixed(1) + ' s of simulated motion';
      } else if (frames.length) {
        status.textContent = 'Latest rover camera scan · movement recording still in progress';
      } else {
        status.textContent = 'Waiting for the rover to begin scanning';
      }
      if (frames.length) {
        const frame = frames[frames.length-1];
        if (!current && (!lastFrame || lastFrame.id !== frame.id)) {
          placeGuide(frame.optical);
          lastFrame = frame;
        }
        status.textContent += ' · scan ' + (frame.id+1) + (frame.accepted ? ' added points' : ' did not add points');
      }
      if (data.capturing) status.textContent += ' · scanning now';
      if (scene) for (const frame of accepted.filter(f=>!seen.has(f.id)).slice(0,8)) await addWrist(frame);
    } catch (_) {
      status.textContent = 'Waiting for rover telemetry connection';
    } finally {
      setTimeout(refresh,2000);
    }
  }
  toggle.onclick = () => {
    group.visible = !group.visible;
    wristPoints.visible = group.visible;
    toggle.setAttribute('aria-pressed',String(group.visible));
  };
  follow.onclick = () => {
    if (!current || !scene) return;
    const next = follow.getAttribute('aria-pressed') !== 'true';
    follow.setAttribute('aria-pressed',String(next));
    if (next) applyPose(current);
  };
  refresh();
}

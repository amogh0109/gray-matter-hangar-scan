import * as onboard from './onboard.js'
import * as T from 'three'
import {OrbitControls} from './OrbitControls.js'
import {STLLoader} from './STLLoader.js'

const $ = id => document.getElementById(id)
const query=new URLSearchParams(location.search)
const restricted=document.body.hasAttribute('data-private')
let admission=true
async function privateRun(){
  if(!restricted)return query.get('run')
  $('mobileProfile').value='rbkairos-safety-d435f'
  $('mobileConfig').href='/safety-sensors.json'
  $('profile').disabled=$('mobileProfile').hidden=$('sample').hidden=true
  document.querySelector('aside h1+p').textContent='One world-frame STL in metres · 16 P40 heads and RB-KAIROS Safety. Follow the private link to return later and download the report and cloud.'
  if(location.hash){
    const handle=location.hash.slice(1)
    if(!/^[a-f0-9]{24}\.[\w-]{43}$/.test(handle))throw Error('Invalid private link')
    const res=await fetch('/access',{method:'POST',headers:{'X-Scan-Lab':'1'},body:handle,cache:'no-store'})
    if(!res.ok)throw Error('Invalid or expired result link')
    $('drop').hidden=$('start').hidden=$('profile').hidden=$('depthNoise').hidden=$('depthNote').hidden=true
    const back=document.createElement('a')
    back.href='/'
    back.textContent='Start another upload'
    $('profile').after(back)
    document.querySelector('aside h1').textContent='Private result'
    document.querySelector('aside h1+p').textContent='Save this full URL privately. Anyone with it can open this job for seven days after completion.'
    return handle.slice(0,24)
  }
  const res=await fetch('/readyz',{cache:'no-store'})
  admission=res.ok
  if(!admission){
    const reason=(await res.json()).state
    status('Uploads paused',reason==='busy'?'Another survey is running. Refresh to retry.':'Insufficient worker headroom. Existing links remain available.')
  }
  return null
}
const host = $('scene'), scene = new T.Scene(), camera = new T.PerspectiveCamera(42,1,.01,550)
const canvas=document.createElement('canvas')
const context=canvas.getContext('webgl2',{antialias:true,alpha:true})
const renderer=context?new T.WebGLRenderer({canvas,context,antialias:true, alpha:true}):null
renderer?.setPixelRatio(Math.min(1.6,devicePixelRatio))
host.append(canvas)
if(!renderer){
  $('toolbar').querySelectorAll('button:not(#cameraToggle),select').forEach(ctrl=>ctrl.disabled=true)
  $('key').textContent='3D unavailable · WebGL 2 required · camera and downloads available'
}
camera.up.set(0,0,1)
const controls = new OrbitControls(camera,canvas)
controls.minDistance=.14
controls.maxDistance=245
const sunlight = new T.DirectionalLight(0xfff8eb,2.4)
sunlight.position.set(25,-41,55)
scene.add(sunlight,new T.HemisphereLight(0xe8f6ff,0xabc9e3,1.7))
const grid = new T.GridHelper(80,40,0x486478,0x294052)
grid.rotation.x=Math.PI/2
grid.scale.z=.90
scene.add(grid)
let dirty=true, wall, cloud, rover, scanner, guides, stations=[], frames=[], playing=false, time=0, contacts=[]
const fixed=new T.Group(), routes=new T.Group(), hits=new T.Group()
scene.add(routes,hits,fixed)
controls.addEventListener('change',()=>dirty=true)
new ResizeObserver(()=>{
  camera.aspect=host.clientWidth/host.clientHeight
  camera.updateProjectionMatrix()
  renderer?.setSize(host.clientWidth,host.clientHeight)
  dirty=true
}).observe(host)

async function get(url,binary=false,options={}) {
  const res=await fetch(url,options)
  if(!res.ok) throw Error((await res.json()).message)
  return binary?res.arrayBuffer():res.json()
}
async function model(type) {
  const buf=await get('/'+type+'.bin',true), group=new T.Group()
  const n=new DataView(buf).getUint32(0,true)
  const parts=JSON.parse(new TextDecoder().decode(new Uint8Array(buf,4,n)))
  let offset=n+4
  for(const [name,rgb,pivot,count] of parts){
    const geometry=new T.BufferGeometry()
    geometry.setAttribute('position',new T.BufferAttribute(new Float32Array(buf,offset,count*3),3))
    offset+=count*12
    geometry.computeVertexNormals()
    const mesh=new T.Mesh(geometry,new T.MeshStandardMaterial({color:new T.Color().setRGB(...rgb.map(v=>v/255),T.SRGBColorSpace),side:T.DoubleSide}))
    mesh.name=name
    mesh.position.fromArray(pivot)
    group.add(mesh)
  }
  return group
}
function lines(pairs,color,opacity=1,dashed=false){
  const geo=new T.BufferGeometry().setFromPoints(pairs.flat().map(p=>new T.Vector3(...p)))
  const style={color,transparent:true,opacity,depthWrite:false}
  const mat=dashed?new T.LineDashedMaterial({...style,dashSize:.55,gapSize:.27}):new T.LineBasicMaterial(style)
  const obj=new T.LineSegments(geo,mat)
  if(dashed)obj.computeLineDistances()
  return obj
}
function dots(points,color,size){
  const geom=new T.BufferGeometry()
  geom.setAttribute('position',new T.BufferAttribute(points,3))
  return new T.Points(geom,new T.PointsMaterial({size,sizeAttenuation:false,color}))
}
let faroHead,p40Head,gstHead
async function survey(scan){
  const leica=scan.model==='Leica ScanStation P40'
  const gst=['trial-p40-gst','trial-p40-gst-multi'].includes(scan.layout)
  if(!leica&&!faroHead)faroHead=await model('scanner')
  if(gst&&!gstHead)gstHead=await model('p40-gst')
  if(leica&&!gst&&!p40Head)p40Head=await model('p40')
  scanner=gst?gstHead:leica?p40Head:faroHead
  $('config').href=leica?'/p40-used.json':'/sensors.json'
  setupStations(scan.stations,leica?guides.p40:guides.fixed)
}
function setupStations(items,guide){
  fixed.clear()
  stations=items
  for(const option of [...$('view').options])if(option.value.startsWith('S'))option.remove()
  for(const s of items)$('view').add(new Option('Station S'+String(s.id).padStart(2,'0'),'S'+s.id))
  for (const s of items) {
    const node=scanner.clone()
    node.position.fromArray(s.xyz)
    if(scanner!==gstHead&&s.rotation?.length===3)node.quaternion.setFromRotationMatrix(new T.Matrix4().setFromMatrix3(new T.Matrix3().set(...s.rotation.flat())))
    else if(s.inverted)node.rotation.x=Math.PI
    const f=lines(guide,0x62cec5,.38)
    f.name='guide'
    node.add(f)
    const tag=document.createElement('canvas')
    tag.width=136;tag.height=62
    const ctx=tag.getContext('2d')
    ctx.fillStyle='#123442';ctx.fillRect(0,0,136,62)
    ctx.font='bold 38px monospace';ctx.fillStyle='#9afae6'
    ctx.fillText('S'+String(s.id).padStart(2,'0'),31,45)
    const label=new T.Sprite(new T.SpriteMaterial({map:new T.CanvasTexture(tag),depthTest:false,sizeAttenuation:false}))
    label.position.z=.013
    label.scale.set(.039,.018,1);label.name='label'
    node.add(label)
    fixed.add(node)
    if(s.lines?.length){
      const rays=lines(s.lines.map(p=>[s.xyz,p]),0xffce86,.25)
      rays.name='rays'+s.id
      routes.add(rays)
    }
  }
  refresh()
}
function showView(){
  const value=$('view').value
  let center=new T.Vector3(0,0,6),delta=new T.Vector3(75,-102,67)
  const scale=Math.max(1,1/camera.aspect)
  if(value==='top')delta.set(0,-.01,120)
  if(value==='cloud'){
    if(!cloud?.geometry.attributes.position.count){$('view').value='home';return showView()}
    cloud.geometry.computeBoundingSphere()
    const s=cloud.geometry.boundingSphere
    center=s.center.clone();delta.normalize().multiplyScalar(Math.max(1,s.radius*3))
  }
  if(value==='rover'){
    if(!rover){$('view').value='home';return showView()}
    center=rover.position.clone().add(new T.Vector3(0,0,.35))
    delta.set(1.1,-1.55,.86)
  }
  if(value.startsWith('S')){
    center.fromArray(stations.find(s=>s.id===Number(value.slice(1))).xyz)
    delta.set(.34,-.42,.17)
    if(scanner===p40Head){center.z-=.05;delta.multiplyScalar(1.70)}
    if(scanner===gstHead){center.z-=.76;delta.multiplyScalar(5.9)}
  }
  if(value.startsWith('C')){
    center.fromArray(contacts[Number(value.slice(1))].xyz)
    delta.set(1.4,-1.9,1)
  }
  camera.position.copy(center).addScaledVector(delta,scale)
  controls.target.copy(center)
  controls.update()
  refresh()
}
const active=id=>$(id).getAttribute('aria-pressed')==='true'
function refresh(){
  const v=$('view').value
  if(wall)wall.visible=active('walls')
  routes.visible=active('path')
  if(rover)rover.getObjectByName('guide').visible=active('fov')
  if($('sensorKey'))$('sensorKey').hidden=!rover||!active('fov')||v!=='rover'||!guides?.acquisition
  fixed.children.forEach((n,i)=>{
    n.getObjectByName('guide').visible=active('fov')
    const rays=routes.getObjectByName('rays'+stations[i].id)
    if(rays)rays.visible=v==='S'+stations[i].id&&active('fov')
    n.getObjectByName('label').visible=['top','home'].includes(v)
    n.getObjectByName('label').position.z=stations[i].inverted?-.8:.8
  })
  dirty=true
}
for(const id of ['walls','path','fov'])$(id).onclick=()=>{
  $(id).setAttribute('aria-pressed',String(!active(id)));refresh()
}
$('view').onchange=showView
function status(label,msg,busy=false) {
  $('state').textContent=label
  $('message').textContent=msg
  $('start').disabled=busy||!admission||!$('file').files.length
  $('file').disabled=busy||!admission
  $('sample').disabled=busy
  $('profile').disabled=busy||restricted
  $('mobileProfile').disabled=busy||restricted
  $('depthNoise').disabled=busy||restricted
  document.querySelector('progress').hidden=!busy
}
function fail(err){onboard.endLive();status('Run unavailable',err.message)}
$('file').onchange=()=>{
  const f=$('file').files[0]
  if(!f)return
  $('filename').textContent=f.name
  status('Ready to acquire',(f.size/1048576).toFixed(2)+' MiB · STL in metres')
  if(!/\.stl$/i.test(f.name)||f.size>33554432){
    $('start').disabled=true;$('message').textContent='Choose an STL of at most 32 MiB.'
  }
}
async function submit(sample){
  try{
    status('Uploading','Preparing an independent run…',true)
    const result=await get(sample?'/sample':'/scan',false,{method:'POST',body:sample?null:$('file').files[0],headers:{'Content-Type':'application/octet-stream','X-Scan-Lab':'1','X-Profile':$('profile').value,'X-Mobile-Profile':$('mobileProfile').value,'X-Depth-Noise-Profile':$('depthNoise').value}})
    if(restricted){
      location.replace('/?view=result#'+result.handle)
      return
    }
    location.replace('/?run='+result.key)
  }catch(e){fail(e)}
}
$('start').onclick=()=>submit(false)
$('sample').onclick=()=>submit(true)
let revisions=[], currentRoute, revision=-1, marker
function updateRoute(path){
  if(currentRoute){
    routes.remove(currentRoute)
    currentRoute.geometry.dispose()
    currentRoute.material.dispose()
    currentRoute=null
  }
  if(path?.length>1){
    const pts=path.map(([x,y])=>[x,y,.08])
    currentRoute=lines(pts.slice(1).map((p,i)=>[pts[i],p]),0xffcb68)
    currentRoute.material.depthTest=false
    currentRoute.renderOrder=4
    routes.add(currentRoute)
  }
  dirty=true
}
function tracking(r){
  if(!r)return
  if(!marker){
    marker=dots(new Float32Array([0,0,.15]),0xffffff,11)
    marker.material.depthTest=false
    marker.renderOrder=5
    routes.add(marker)
  }
  if(revision!==r.replans){
    updateRoute(r.path)
    revision=r.replans
  }
  marker.position.set(...r.xy,0)
  $('notes').textContent='Odometry · '+r.t.toFixed(1)+' s · plan '+r.replans+' · '+r.status
  dirty=true
}
async function load(key){
  const base='/runs/'+key+'/'
  document.body.classList.add('has-run')
  let fixedPreview
  for(;;){
    const s=await get(base+'status.json')
    if(s.state==='failed')throw Error(s.message)
    if(s.state==='staged'){
      const scan=await get(base+'run.json')
      status('Fixed survey saved',s.message)
      $('notes').textContent=scan.profile+' · fixed measurements · no rover execution'
      $('count').textContent=scan.points.toLocaleString()
      $('duration').textContent=scan.duration_s==null?(scan.acquisition?.engineering_trial?'~'+scan.acquisition.sample_time_estimate_s+' s':'Unknown'):scan.duration_s.toFixed(1)+' s'
      $('ply').href=base+'scan.ply'
      $('ply').textContent='Download fixed PLY ↓'
      $('summary').href=base+'fixed-stage.json'
      $('summary').download='fixed-stage.json'
      $('log').href=base+'run.json'
      $('details').parentElement.hidden=$('plan').hidden=true
      $('report').hidden=false
      await survey(scan)
      const res=await fetch(base+'display.bin')
      if(res.ok){
        cloud=dots(new Float32Array(await res.arrayBuffer()),0x72d7c8,1.6)
        scene.add(cloud)
      }
      $('notes').textContent=scan.status+' · '+scan.stations.length+' stations · fixed only'
      showView()
      return
    }
    if(s.state==='done')break
    onboard.select(s.mobile_profile)
    onboard.live(base,s)
    status(s.camera_closed?'Finalizing':s.tracking?'Exploring':'Surveying',
      s.camera_closed?'Verifying scan and archive':s.route?.status||(s.tracking?'Starting onboard acquisition':s.message),true)
    if(s.tracking&&!fixedPreview){
      fixedPreview=dots(new Float32Array(await get(base+'display.bin',true)),0x72d7c8,1.6)
      await survey(await get(base+'run.json'))
      scene.add(fixedPreview)
      dirty=true
    }
    tracking(s.route)
    await new Promise(resolve=>setTimeout(resolve,s.tracking?180:750))
  }
  onboard.endLive()
  if(fixedPreview){
    scene.remove(fixedPreview)
    fixedPreview.geometry.dispose()
    fixedPreview.material.dispose()
  }
  if(marker)routes.remove(marker)
  revision=-1
  updateRoute([])
  const [scan,report]=await Promise.all(['run.json','summary.json'].map(n=>get(base+n)))
  const cameraName=onboard.select(scan.mobile_profile)
  $('mobileConfig').href=report.safety_sha256?base+'safety-sensors.json':'/mobile_config.json'
  const mobile=report.stopped?{path:[],stops:[],executed:[]}:await get(base+'mobile.json')
  revisions=mobile.replans||[]
  onboard.replay(base,report.camera_frames?await get(base+'camera/index.json'):null)
  if((!renderer||query.get('camera')==='large')&&report.camera_frames)$('expand').click()
  if(!report.stopped){
    await survey(scan)
    const xyz=new Float32Array(await get(base+'display.bin',true))
    cloud=dots(xyz,0xffffff,xyz.length>240000?1.45:2.3)
    const colors=new Float32Array(xyz.length)
    cloud.geometry.computeBoundingBox()
    const {min,max}=cloud.geometry.boundingBox
    const low=new T.Color(0x2172a9), high=new T.Color(0xa1fed6), color=new T.Color()
    for(let i=2;i<xyz.length;i+=3){
      color.lerpColors(low,high,(xyz[i]-min.z)/Math.max(.001,max.z-min.z)).toArray(colors,i-2)
    }
    cloud.geometry.setAttribute('color',new T.BufferAttribute(colors,3))
    cloud.material.vertexColors=true
    scene.add(cloud)
    if(report.mobile_points){
      const extra=dots(new Float32Array(await get(base+'mobile.bin',true)),0xff83ce,1.7)
      scene.add(extra)
      $('returns').hidden=false
      $('returns').onclick=()=>{
        extra.visible=!extra.visible
        $('returns').setAttribute('aria-pressed',String(extra.visible))
        dirty=true
      }
    }
  } else {
    $('ply').hidden=$('plan').hidden=true
    if((scan.layout||'raised-nine')===guides.layout)await survey(guides)
  }
  for(const p of scan.fiducials)hits.add(dots(new Float32Array(p),0xe2a4ff,9))
  const planned=mobile.path.map(([x,y])=>[x,y,.05])
  if(planned.length>1){
    const proposal=lines(planned.slice(1).map((v,i)=>[planned[i],v]),0xffca76,.95,true)
    proposal.material.depthTest=false
    proposal.renderOrder=2
    routes.add(proposal)
  }
  for(const stop of mobile.stops)if(planned[stop.index])routes.add(lines([[planned[stop.index],stop.aim]],0xf8ad41,.6,true))
  await motion(mobile)
  contacts=[...scan.collisions,...(mobile.collisions||[])]
  const details=$('details')
  function entry(text){const p=document.createElement('p');p.textContent=text;details.append(p)}
  if(report.energy_sha256){
    const energy=await get(base+'energy.json')
    $('summary').textContent='Download report'
    const power=document.createElement('a')
    power.href=base+'energy.json'
    power.textContent='Energy audit · '+energy.status
    power.download='energy.json'
    $('summary').parentElement.after(power)
    entry('Simulation only · physical dispatch disabled · '+energy.status)
    const head=energy.devices?.S01, rover=energy.devices?.rover, charge=energy.charging, budget=energy.mission_budget
    if(head)entry(`16 concurrent P40s · ${head.scan_s} s estimate · ${head.typical_scan_wh.toFixed(2)} Wh typical / ${head.maximum_power_scan_wh.toFixed(2)} Wh peak bound per head during scan`)
    if(rover)entry(`Drive ${rover.drive_s??'unknown'} s · catalog ceiling ${rover.runtime_upper_s/3600} h · actual remaining charge unknown`)
    if(budget){
      const pack=budget.packs.S01
      entry(`All powered · ${budget.accounted_powered_s.toFixed(1)} s debited · ${pack.max_power_debit_wh.toFixed(2)} Wh per scanner at maximum power · ${budget.within_simulation_budget?'within rated window':'budget exceeded'}`)
      entry(budget.known_powered_delay_s==null?'Unmeasured overhead excluded':`Known overhead ${budget.known_powered_delay_s} s`)
    }
    if(charge)entry(`GKL341 × ${charge.gkl341_count} · off-board pair allowance ${charge.concurrent_pair_schedule_s==null?'unknown':charge.concurrent_pair_schedule_s/3600+' h'} · rover recharge ${charge.rover_charge_s==null?'unverified':charge.rover_charge_s+' s'} · ${charge.automatic_credit_wh} Wh automatic credit`)
    for(const gap of energy.gaps??[])entry(gap)
  }
  if(report.instrument_sha256){
    $('config').href=base+'instrument.json'
    entry('Installed support · GST120-9 667301 · GST4 332200 · GDF323 777970')
  }
  if(!restricted && report.physics_sha256 && mobile.sweep?.trace){
    const trace=document.createElement('a')
    trace.href=base+'mobile-physics-motion.bin'
    trace.download='mobile-physics-motion.bin'
    trace.textContent='Physics trace · '+mobile.sweep.trace.rows.toLocaleString()+' rows'
    details.append(trace)
    entry('Recorded joint positions and clearance checks for replay audit only.')
  }
  if(report.merged_points!=null){
    const evidence=await get(base+'fusion.json')
    if(report.mission_sha256){
      const mission=document.createElement('a')
      mission.href=base+'mission.json'
      mission.textContent='Sensor settings and planning inputs'
      mission.download='mission.json'
      details.append(mission)
    }
    if(evidence.sensor_config){
      const cfg=evidence.sensor_config
      entry(`${cfg.variant} · ${cfg.resolution.join(' × ')} · ${cfg.range_m.join('–')} m · ${evidence.depth_noise_profile??'original depth model'}`)
      if(cfg.uncertainty){
        const u=cfg.uncertainty
        entry(`Assumed eligible pixel loss through 2 m · ${(100*u.eligible_loss_through_2m).toFixed(4)}% · ${u.disparity_sigma_px} px disparity scatter · ${(100*u.static_pixel_sigma_ratio).toFixed(4)}% persistent scatter`)
        entry('Simulated conditional losses · '+evidence.frames.reduce((s,f)=>s+(f.depth_losses?.stochastic??0),0).toLocaleString()+' · foreground depths outside fusion gate '+evidence.frames.reduce((s,f)=>s+(f.outside_fusion_gate??0),0).toLocaleString())
      }
    }
    if(mobile.motion_limits){
      const lim=mobile.motion_limits
      entry(`Simulated motion checks · ${lim.operational_caps_met?'within caps':'cap exceeded'} · peak planar acceleration ${lim.observed_peak_planar_m_s2.toFixed(4)} m/s²`)
    }
    if(evidence.sensor_config?.filter){
      entry(evidence.sensor+' · '+evidence.sensor_config.filter.name+' · '+evidence.projector_excluded.toLocaleString()+' excluded by projector visibility')
      entry(evidence.sensor_config.optical.extrinsic)
    }
    if(report.run_sha256){
      const receipt=document.createElement('a')
      receipt.href=base+'request.json'
      receipt.textContent='Upload and output hashes'
      details.append(receipt)
    }
    if(evidence.trajectory_fit){
      const fit=evidence.trajectory_fit
      if(fit.accepted_frames!=null){
        entry('Windowed registration · '+fit.accepted_frames+' corrected · '+fit.odometry_frames+' on odometry')
      }else entry('Registration · '+(fit.accepted?'joint planar ICP accepted':'odometry retained'))
      if(fit.before_m!=null&&fit.after_m!=null){
        entry('Held-out alignment residual · '+(fit.before_m*1000).toFixed(2)+' → '+(fit.after_m*1000).toFixed(2)+' mm · '+fit.held_out+' checks')
      }
    }
    if(evidence.retention)entry('Retained '+evidence.mobile_points.toLocaleString()+' of '+evidence.raw_points.toLocaleString()+' mobile foreground samples · see Fusion for rejection reasons')
  }
  if(scan.profile==='1/1'&&!report.stopped){
    const bundle=document.createElement('a')
    bundle.download='scan-'+key+'.zip'
    bundle.href=base+'bundle.zip'
    bundle.textContent='Export run ZIP64 · save to a large drive'
    const timing=document.createElement('a')
    timing.href=base+'timing.json'
    timing.textContent='Time and battery assumptions'
    timing.target='_blank'
    if(restricted)$('summary').parentElement.after(timing)
    else $('summary').parentElement.after(bundle,document.createElement('br'),timing)
  }
  if(report.fixed_stage){
    entry('Reused verified stage '+report.fixed_stage+' · fixed processing '+report.fixed_processing_wall_s+' s · resumed processing '+report.resume_processing_wall_s+' s')
  }
  if(report.fixed_sha256){
    $('proposal').hidden=false
    $('proposal').href=base+'proposal.json'
  }
  if(revisions.length)entry(revisions.length+' route decisions · '+mobile.duration_s+' s on mobile clock')
  for(const [i,r] of revisions.entries()){
    const jump=document.createElement('button')
    jump.className='jump'
    jump.textContent='▶ '+r.time+' s · '+r.mode
    jump.onclick=()=>{playback(false);jumpTo(r.time)}
    details.append(jump)
    entry(r.reason+' → '+r.outcome)
  }
  entry((report.displayed+(report.mobile_displayed||0)).toLocaleString()+' display points · full PLY available')
  entry((report.motion_refreshed_from?'Motion refresh wall time ':'Processing wall time ')+report.processing_wall_s+' s')
  if(scan.layout?.startsWith('trial-p40-gst')){
    const seating=await get(base+'physics-seating.json')
    for(const p of seating.planned_seating)hits.add(dots(new Float32Array(p.xyz),0x72d7c8,4))
    entry('GST120-9 · '+seating.planned_seating.length+' planned foot contacts · '+seating.raw_events.length+' raw contacts')
    const a=document.createElement('a')
    a.href=base+'physics-seating.json'
    a.textContent='Fixed installation and raw contact log'
    details.append(a)
    if(mobile.support_audit){
      const check=document.createElement('a')
      check.href=base+'mobile-physics-seating.json'
      check.textContent='Mobile scene installation check'
      details.append(check)
    }
  }
  if(guides.acquisition&&frames.length)entry('S300 · 270° acquired including violet edges · 240° used for navigation. '+cameraName+' depth · 87° × 58°.')
  if(scan.model)entry(scan.model+' · '+scan.stations.length+' fixed heads')
  if(scan.acquisition?.engineering_trial){
    entry('Engineering trial · inferred row and seam geometry · '+(scan.acquisition.support_check?'tripod dimensions approximate':'tripod collisions unverified'))
    if(report.powered_delay){
      const d=report.powered_delay
      entry(`Powered allowances · ${d.postprocessing_s.toFixed(1)} s fixed processing · ${d.handoff_s.toFixed(1)} s handoff · ${d.planning_s.toFixed(1)} s planning · ${d.declared_s.toFixed(1)} s extra declared`)
    }
    if(mobile.duration_s!=null)entry('Sequential time estimate · '+(scan.acquisition.sample_time_estimate_s+mobile.duration_s).toFixed(1)+' s including rover. No startup or transfer estimate.')
    entry('Estimated sweep '+scan.acquisition.sample_time_estimate_s+' s · '+scan.acquisition.sample_energy_estimate_wh_per_station+' Wh per head')
  }
  if(scan.acquisition)entry(scan.acquisition.rays_per_station.toLocaleString()+' rays per station · stride '+scan.acquisition.stride)
  if(mobile.path.length)entry(mobile.stops.length+' proposed stops · '+(mobile.visited||[]).length+' visited · '+(mobile.points||0)+' mobile points')
  for(const [i,check] of (mobile.inspections||[]).entries()){
    entry('Stop '+(i+1)+' · '+check.nearby_depth_returns+' depth returns within '+check.search_radius_m+' m of aim')
  }
  for (const s of scan.stations){
    if(restricted){
      entry('S'+String(s.id).padStart(2,'0')+' · '+s.points.toLocaleString()+' points')
      continue
    }
    const a=document.createElement('a')
    a.textContent='S'+String(s.id).padStart(2,'0')+' · '+s.points.toLocaleString()+' points'
    a.href=base+'evidence/S'+String(s.id).padStart(2,'0')+'.npz'
    a.download=''
    details.append(a)
    if(s.retained){
      const raw=document.createElement('a')
      raw.textContent=' · ray records'
      raw.href=base+s.retained
      raw.download=''
      details.append(raw)
    }
    details.append(document.createElement('br'))
  }
  for(const c of mobile.hull_stops||[]){
    hits.add(dots(new Float32Array(c.xyz),0xffb547,12))
    entry('Unconfirmed hull stop · '+c.time.toFixed(3)+' s · '+c.parts.join(' / '))
  }
  for(const [i,c] of contacts.entries()){
    const [x,y,z]=c.xyz
    hits.add(lines([[[x-.28,y,z-.28],[x+.28,y,z+.28]],[[x+.28,y,z-.28],[x-.28,y,z+.28]],[[x,y-.35,z],[x,y+.35,z]]],0xff4655))
    const marker=dots(new Float32Array(c.xyz),0xff4655,10)
    marker.material.depthTest=false
    marker.renderOrder=5
    hits.add(marker)
    $('view').add(new Option('Contact '+(i+1),'C'+i))
    entry(c.time+' s · '+c.parts.join(' / '))
  }
  for (const [id,name] of Object.entries({ply:'scan.ply',log:'run.json',plan:'mobile.json',summary:'summary.json'}))$(id).href=base+name
  if(report.merged_points!=null){
    $('fusion').hidden=false
    $('totals').textContent=report.points.toLocaleString()+' fixed + '+report.mobile_points.toLocaleString()+' mobile'
    for(const [id,name] of Object.entries({ply:'merged.ply',fixedPly:'scan.ply',mobilePly:'mobile.ply',fusionLog:'fusion.json'}))$(id).href=base+name
    $('ply').download='merged.ply'
    $('ply').textContent='Download merged PLY ↓'
    const a=document.createElement('a')
    a.href=base+'mobile_evidence.npz'
    a.download=''
    a.textContent='Mobile depth evidence'
    if(!restricted)details.prepend(a,document.createElement('br'))
  }
  $('count').textContent=(report.merged_points??report.points).toLocaleString()
  $('duration').textContent=report.duration_s==null?(scan.acquisition?.engineering_trial?'~'+scan.acquisition.sample_time_estimate_s+' s':'Unknown'):report.duration_s.toFixed(1)+' s'
  $('report').hidden=false
  $('notes').textContent=(report.stopped?'Stopped at placement':'Replay · '+scan.profile+' · fixed pose estimates')+' · '+contacts.length+' collisions · '+scan.fiducials.length+' fiducials'
  if($('notes').dataset.staging)$('notes').textContent+=' · Rover at nominal staging only'
  if(contacts.length)$('view').value='C0'
  const distance=mobile.executed_distance_m
  const travel=distance==null?'':' · '+distance.toFixed(2)+' m · '+mobile.visited.length+'/'+mobile.stops.length+' stops'
  status('Run report',report.scan+' · '+report.mobile+travel)
  showView()
}
async function init(){
  showView()
  const [map,config]=await Promise.all([new STLLoader().loadAsync('/hangar.stl'),get('/guides.json')])
  wall=new T.LineSegments(new T.EdgesGeometry(map,20),new T.LineBasicMaterial({color:0x8da4b9,transparent:true,opacity:.29}))
  scene.add(wall)
  guides=config
  if(config.mobile_profiles){
    $('mobileProfile').hidden=false
    $('mobileProfile').value=config.mobile_profile
    $('mobileProfile').onchange=()=>{
      $('mobileConfig').href=$('mobileProfile').value==='rbkairos-safety-d435f'?'/safety-sensors.json':'/mobile_config.json'
    }
    $('mobileProfile').onchange()
  }
  const noise=$('depthNoise'),note=$('depthNote')
  if(restricted)$('mobileProfile').value=config.mobile_profile
  noise.value=config.depth_noise_profile??'legacy'
  noise.disabled=restricted
  const selectDepth=()=>{
    const safety=$('mobileProfile').value==='rbkairos-safety-d435f'
    if(!safety)noise.value='legacy'
    noise.hidden=note.hidden=!safety
    if(safety)$('mobileConfig').href=noise.value==='legacy'?'/safety-sensors.json':'/depth-envelope-v1.json'
    const cfg=config.envelope
    note.textContent=noise.value==='legacy'?'Next scan · original 0.30–3 m model':
      'Next scan · '+cfg.range_m.join('–')+' m · '+(100*cfg.dropout).toFixed(4)+'% assumed loss through 2 m on visible pixels'
  }
  $('mobileProfile').addEventListener('change',selectDepth)
  noise.onchange=selectDepth
  selectDepth()
  if(config.sample_available===false)$('sample').hidden=true
  const key=await privateRun()
  if(key&&/^[a-f0-9]{24}$/.test(key)){
    $('notes').textContent='Waiting for measured layout'
    await load(key)
  }else{
    await survey(config)
    $('notes').textContent='Nominal layout · FOV guides at 1 m'
  }
}


async function motion(mobile) {
  frames=mobile.trajectory||[]
  if(!mobile.launch)return
  rover=await model('rover')
  const layer=mobile.mobile_hardware?.filter_mesh
  if(layer){
    const geo=new T.BufferGeometry()
    geo.setAttribute('position',new T.Float32BufferAttribute(layer.vertices.flat(),3))
    geo.setIndex(layer.faces.flat())
    geo.computeVertexNormals()
    const mesh=new T.Mesh(geo,new T.MeshStandardMaterial({color:0x1f0f1c,side:T.DoubleSide}))
    mesh.name=layer.name
    rover.add(mesh)
  }
  const guide=new T.Group()
  guide.add(lines(guides.rover,0x71a8ff,.44))
  if(guides.acquisition)guide.add(lines(guides.acquisition,0xc07df7,.72))
  guide.name='guide'
  rover.add(guide)
  rover.position.set(...mobile.launch,0)
  scene.add(rover)
  if(!frames.length){
    $('notes').dataset.staging='true'
    return
  }
  const track=frames.map(p=>[...p.xy,.08])
  const traveled=lines(track.slice(1).map((pt,i)=>[track[i],pt]),0x88baff)
  traveled.material.depthTest=false
  traveled.renderOrder=3
  routes.add(traveled)
  $('time').max=frames.length-1
  $('playback').hidden=frames.length<2
  jumpTo(Number(query.get('t'))||0)
  if(frames.length>1&&query.get('play')==='1')playback(true)
}
function jumpTo(target){
  const i=frames.findLastIndex(f=>f.time<=target)
  if(frames.length)pose(Math.max(0,i))
}
function pose(i){
  const p=frames[i]
  time=p.time
  const decision=revisions.findLastIndex(r=>r.time<=time)
  if(decision!==revision){
    updateRoute(revisions[decision]?.path)
    revision=decision
  }
  const r=revisions[decision]
  const text=r?'Plan '+(decision+1)+'/'+revisions.length+' · '+r.mode+' · '+(time>=r.ended?r.outcome:r.reason):'MuJoCo · onboard replay'
  onboard.seek(time,text)
  const old=rover.position.clone()
  rover.position.set(...p.xy,0);rover.rotation.z=p.yaw
  if($('view').value==='rover'){
    const delta=rover.position.clone().sub(old)
    camera.position.add(delta)
    controls.target.add(delta)
    controls.update()
  }
  guides.wheels.forEach((name,k)=>rover.getObjectByName(name).rotation.y=p.wheels[k])
  $('time').value=i
  document.querySelector('output').textContent=p.time.toFixed(1)+' / '+frames.at(-1).time.toFixed(1)+' s'
  dirty=true
}
function playback(on){
  clock=0
  playing=on
  $('play').textContent=on?'Pause':'Play'
}
$('play').onclick=()=>{
  if(!playing&&time>=frames.at(-1).time)pose(0)
  playback(!playing)
}
$('time').oninput=()=>{playback(false);pose(+$('time').value)}
let last=performance.now(),clock=0
function frame(now) {
  const dt=Math.min(.25,(now-last)/1000)
  last=now
  if(playing){
    clock+=dt*parseFloat($('speed').value)
    let i=+$('time').value
    while(i<frames.length-1 && clock>=frames[i+1].time-frames[i].time){
      clock-=frames[i+1].time-frames[i].time
      ++i
    }
    if(i!==+$('time').value)pose(i)
    if(i===frames.length-1){playback(false);clock=0}
  }
  if(dirty){renderer?.render(scene,camera);dirty=false}
  requestAnimationFrame(frame)
}
requestAnimationFrame(frame)
init().catch(fail)


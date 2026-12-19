// The display reads published images. It never sends pixels back to the worker.
const $ = id => document.getElementById(id)
const panel=$('monitor'), lens=$('lens')
let frames=[], root, lastFile, mode, changed=0
let camera='D435'
export function select(key){
  camera=key==='rbkairos-safety-d435f'?'D435f':'D435'
  $('cameraName').textContent=camera
  lens.alt='Simulated rover view · '+camera
  return camera
}
function size(large){
  panel.classList.toggle('large',large)
  $('expand').textContent=large?'Inset':'Expand'
}
$('expand').onclick=()=>size(!panel.classList.contains('large'))
$('cameraToggle').onclick=()=>{
  panel.hidden=!panel.hidden
  $('cameraToggle').setAttribute('aria-pressed',String(!panel.hidden))
}
function show(base,live){
  root=base+'camera/'
  panel.hidden=$('cameraToggle').hidden=false
  $('cameraToggle').setAttribute('aria-pressed','true')
  size(live)
}
function label(value){
  $('feedMode').textContent=value
  $('feedMode').classList.toggle('live',value==='● LIVE')
}
function image(entry){
  if(!entry || lastFile===entry.file)return
  lastFile=entry.file
  changed=performance.now()
  lens.onload=()=>{
    $('waiting').hidden=true
    lens.hidden=false
    $('stamp').textContent=entry.t.toFixed(1)+' s · '+camera+' sim'
  }
  lens.onerror=()=>{
    lens.hidden=true
    $('waiting').hidden=false
    $('waiting').textContent='Frame unavailable'
  }
  lens.src=root+entry.file
}
export function live(base,status){
  if(!root)show(base,true)
  const r=status.route
  image(status.camera)
  label(status.camera_closed?'Saved':!lastFile?'Standby':performance.now()-changed>2500?'Last frame':'● LIVE')
  $('telemetry').textContent=r?'Plan '+r.replans+' · '+r.status+' · odometry '+r.xy.map(x=>x.toFixed(1)).join(', ')+' m':'MuJoCo · simulated optical view'
}
export function endLive(){
  if(root)label('Stopped')
}
export function replay(base,archive){
  if(!archive?.frames.length){
    panel.hidden=$('cameraToggle').hidden=true
    return
  }
  frames=archive.frames
  show(base,false)
  label('Replay')
  $('archive').hidden=false
  $('archive').href=root+'index.json'
  $('telemetry').textContent=frames.length.toLocaleString()+' saved frames · MuJoCo'
  image(frames[0])
}
export function seek(t,text){
  if(!frames.length)return
  let a=0,b=frames.length
  while(a+1<b){
    const i=(a+b)>>1
    if(frames[i].t<=t)a=i
    else b=i
  }
  if(text&&mode!==text){
    mode=text
    $('telemetry').textContent=text
  }
  image(frames[a])
}


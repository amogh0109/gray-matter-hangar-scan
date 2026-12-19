import * as T from 'three'
import {OrbitControls} from '/OrbitControls.js'
const $=id=>document.getElementById(id)
const put=(id,s)=>$(id).textContent=s
async function fetchOK(path,options){
  const r=await fetch(path,options)
  if(!r.ok)throw Error('Local request failed ('+r.status+') '+path)
  return r
}
const status=async()=>await (await fetchOK('/status')).json()
async function watch(){
  const s=await status()
  put('status',s.message)
  if(!s.working){if(s.ready)location.reload();return}
  setTimeout(watch,2000)
}
async function boot(){
  const s=await status()
  if(s.upload){
    $('upload').style.display='block'
    $('upload').querySelector('input').onchange=async e=>{
      if(!e.target.files[0])return
      try{
        await fetchOK('/new',{method:'POST',body:e.target.files[0]})
        watch()
      }catch{put('status','Upload held. Check capacity and local worker settings.')}
    }
  }
  if(!s.ready){put('message',s.message);if(s.working)watch();return}
  const [data,gst]=await Promise.all(['/model','/gst'].map(async p=>(await fetchOK(p)).arrayBuffer()))
  function packet(buffer){
    const length=new DataView(buffer).getUint32(0,true)
    const info=JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,4,length)))
    let pos=4+length
    return [info,n=>{const v=new Float32Array(buffer,pos,n);pos+=4*n;return v}]
  }
  const [m,take]=packet(data),[p40,chunk]=packet(gst)
  if(m.compact)$('facts').querySelector('small').textContent='P40 via MuJoCo Warp · MR130 via '+m.backend+' · Physical dispatch disabled'
  put('numbers',m.total.toLocaleString()+' measured rows · display subset')
  put('ply','PLY · '+(m.size/1e9).toFixed(2)+' GB')
  $('ply').title='Save to a drive with enough free space. This is a full-size file.'
  const good=m.exposures.filter(x=>x.accepted).length
  put('checks',good+' / '+m.exposures.length+' wrist views accepted · '+m.events.length+' motion events')
  $('checks').title=m.seating.length+' fixed seating witnesses recorded separately. See Motion.'
  const renderer=new T.WebGLRenderer({antialias:true})
  renderer.setPixelRatio(Math.min(devicePixelRatio,1.7))
  document.body.append(renderer.domElement)
  const scene=new T.Scene(), camera=new T.PerspectiveCamera(48,1,.02,400)
  scene.background=new T.Color(0x07121d)
  camera.up.set(0,0,1)
  const controls=new OrbitControls(camera,renderer.domElement)
  controls.minDistance=.28;controls.maxDistance=170
  controls.enableDamping=true
  const light=new T.DirectionalLight(0xfff3e0,2.15)
  light.position.set(8,-10,18)
  scene.add(light,new T.HemisphereLight(0xf0faff,0x8ca5c1,1.85))
  const grid=new T.GridHelper(80,40,0x33536a,0x152d40)
  grid.rotation.x=Math.PI/2;scene.add(grid)
  function resize(){
    camera.aspect=innerWidth/innerHeight
    renderer.setSize(innerWidth,innerHeight)
    camera.updateProjectionMatrix()
  }
  addEventListener('resize',resize);resize()
  const guides=[],clouds=[]
  function geometry(xyz){
    const g=new T.BufferGeometry()
    g.setAttribute('position',new T.BufferAttribute(xyz,3));return g
  }
  function mesh(xyz,rgb){
    const g=geometry(xyz);g.computeVertexNormals()
    return new T.Mesh(g,new T.MeshStandardMaterial({color:new T.Color(...rgb.map(v=>v/255)).convertSRGBToLinear(),roughness:.68,side:T.DoubleSide}))
  }
  function points(v,color,size){
    const cloud=new T.Points(geometry(v),new T.PointsMaterial({size,color,sizeAttenuation:false}))
    scene.add(cloud);clouds.push(cloud);return cloud
  }
  const base=points(take(3*m.fixed),0x79c2eb,1.7)
  const shots=m.exposures.map(x=>points(take(3*x.count),0xffac46,2))
  let t=0,shown=-1
  if(m.live){
    document.querySelector('h1').textContent='Registered measurements'
    put('message','Running · '+good+' of '+m.exposures.length+' closed views accepted')
    put('checks',m.wrist.toLocaleString()+' wrist points · motion log pending')
    for(const el of document.querySelectorAll('#tools a,#tools button'))el.hidden=true
    for(const id of ['home','points','wrist','scan'])$(id).hidden=false
    $('play').parentElement.hidden=true
    put('caption','Closed frames only · Drag to orbit · Scroll to zoom · Motion and full export unlock when sealed')
    const home=()=>{controls.target.set(0,0,5);camera.position.set(-54,-61,48).multiplyScalar(Math.max(1,1/camera.aspect));controls.update()}
    home()
    $('home').onclick=home
    $('points').onclick=()=>{base.visible=$('points').classList.toggle('on');put('points',base.visible?'Fixed on':'Fixed off')}
    put('points','Fixed on')
    let i=m.exposures.length-1
    if(i>=0){
      t=m.exposures[i].time
      $('wrist').classList.add('on');updateDepth()
      $('wrist').onclick=()=>{$('wrist').classList.toggle('on');updateDepth()}
      $('scan').onclick=()=>{
        i=(i+1)%m.exposures.length;t=m.exposures[i].time
        $('wrist').classList.add('on');updateDepth()
        if(m.exposures[i].count){
          shots[i].geometry.computeBoundingSphere()
          const c=shots[i].geometry.boundingSphere.center
          controls.target.copy(c);camera.position.copy(c).add(new T.Vector3(1,-1.5,-1.5))
        }
      }
    }
    function orbit(){controls.update();renderer.render(scene,camera);requestAnimationFrame(orbit)}
    orbit()
    setInterval(async()=>{const current=await status();if(!current.pending||current.closed!==m.exposures.length)location.reload()},8000)
    return
  }
  function line(root,segments,color,opacity=.52){
    const l=new T.LineSegments(geometry(new Float32Array(segments.flat(3))),new T.LineBasicMaterial({color,opacity,transparent:true,depthWrite:false}))
    root.add(l);guides.push(l);return l
  }
  const parts=m.product.map(([name,color,n])=>{
    const o=mesh(take(3*n),color)
    o.name=name;scene.add(o);return o
  })
  const baseGuide=new T.Group(),eyeGuide=new T.Group()
  scene.add(baseGuide,eyeGuide)
  parts.push(baseGuide,eyeGuide)
  const frames=take(m.track.length*parts.length*12)
  parts.forEach(o=>o.matrixAutoUpdate=false)
  line(baseGuide,m.navigation,0x3dceae,.32)
  line(baseGuide,m.acquisition,0x7888aa,.33)
  line(baseGuide,m.inactive,0x8396a6,.21)
  const [fx,fy]=m.fov.map(a=>Math.tan(a*Math.PI/360))
  const ring=z=>[[1,1],[1,-1],[-1,-1],[-1,1]].map(([x,y])=>[z*fx*x,z*fy*y,z])
  const rays=[],corners=m.distance.map(ring)
  for(let i=0;i<4;i++){
    for(const r of corners)rays.push([r[i],r[(i+1)%4]])
    rays.push([[0,0,0],corners[1][i]])
  }
  const fan=line(eyeGuide,rays,0xffb43c,1)
  const tripod=new T.Group()
  for(const [k,rgb,center,n] of p40)tripod.add(mesh(chunk(n*3),rgb))
  for(const s of m.stations){
    const o=tripod.clone()
    const a=[...s.rotation.flat()]
    o.position.set(...s.xyz)
    o.setRotationFromMatrix(new T.Matrix4().set(...a.slice(0,3),0,...a.slice(3,6),0,...a.slice(6),0,0,0,0,1))
    line(o,m.p40,0x6dbfff,.28).scale.setScalar(1.7)
    scene.add(o)
  }
  function route(path,color,dashed=false){
    const g=new T.BufferGeometry().setFromPoints(path.map(v=>new T.Vector3(...v)))
    const o=new T.Line(g,dashed?new T.LineDashedMaterial({color,dashSize:.18,gapSize:.12}):new T.LineBasicMaterial({color}))
    o.computeLineDistances();scene.add(o);return o
  }
  for(const path of m.routes)route(path.map(p=>[...p,.025]),0xd2adff,true)
  const path=route(m.track.map(v=>[v[1],v[2],.04]),0x77edd2)
  const events=m.events.map(e=>{
    const mark=points(new Float32Array(e.xyz),e.confirmed?0xff3268:0xffa400,18)
    clouds.pop();mark.material.depthTest=false;mark.renderOrder=10;return mark
  })
  const end=m.duration
  t=Math.min(end,(m.exposures[0]?.time??end)+.6)
  let playing=false,follow=false,last=null
  const at=()=>m.track.findLastIndex(r=>r[0]<=t+.0001)
  const position=()=>{const r=m.track[Math.max(0,at())];return new T.Vector3(r[1],r[2],.94)}
  function target(f){
    follow=f
    controls.target.copy(f?position():new T.Vector3(0,0,5))
    camera.position.copy(controls.target).add(f?new T.Vector3(2.5,-3,1.2):new T.Vector3(-54,-61,43).multiplyScalar(Math.max(1,1.1/camera.aspect)))
    controls.update()
    $('close').classList.toggle('on',f)
    $('home').classList.toggle('on',!f)
    last=null
  }
  function play(v){playing=v;put('play',v?'Pause':'Play')}
  $('seek').max=end
  async function updateDepth(){
    const index=m.exposures.findLastIndex(x=>x.time<=t)
    const visible=index>=0&&$('wrist').classList.contains('on')
    $('depth').hidden=!visible
    if(!visible||shown===index)return
    shown=index
    const ctx=$('axial').getContext('2d')
    ctx.clearRect(0,0,612,512)
    put('shotLabel','Verifying measured frame…')
    try{
      const buf=await (await fetchOK('/depth/'+index)).arrayBuffer()
      if(index!==shown)return
      const z=new Float32Array(buf)
      if(z.length!==612*512)throw Error('Bad frame')
      const image=ctx.createImageData(612,512)
      for(let k=0;k<z.length;k++){
        if(!z[k])continue
        const s=Math.min(1,Math.max(0,(z[k]-.8)/1.9))
        image.data.set([255-200*Math.min(1,s*2),203+32*Math.sin(Math.PI*2*s)-80*s,82+168*s,255],4*k)
      }
      ctx.putImageData(image,0,0)
      const x=m.exposures[index]
      put('shotLabel',x.time.toFixed(2)+' s · '+(x.accepted?'Registered':'Rejected')+' · 0.8–2.7 m · dark = no depth')
    }catch{put('shotLabel','Depth unavailable')}
  }
  $('wrist').onclick=()=>{$('wrist').classList.toggle('on');updateDepth()}
  $('seek').oninput=e=>{play(false);t=Number(e.target.value)}
  $('play').onclick=()=>{if(t>=end)t=0;play(!playing)}
  $('close').onclick=()=>target(true)
  $('home').onclick=()=>target(false)
  $('scan').onclick=()=>{
    const shot=m.exposures.find(v=>v.time>t+.1)??m.exposures[0]
    if(shot){play(false);t=shot.time+.7;target(true)}
  }
  for(const [id,items] of [['fov',guides],['points',clouds]]){
    $(id).onclick=()=>{const show=$(id).classList.toggle('on');for(const o of items)o.visible=show}
  }
  let then=performance.now()
  function render(now){
    if(playing){t=Math.min(end,t+Math.min(.2,(now-then)/1000)*Number($('speed').value));if(t>=end)play(false)}
    then=now
    const k=Math.max(0,at())
    if(last!==k){
      const p=position()
      if(follow&&last!==null){
        const r=m.track[last],change=p.clone().sub(new T.Vector3(r[1],r[2],.94))
        camera.position.add(change);controls.target.add(change)
      }
      parts.forEach((obj,j)=>{
        const i=(k*parts.length+j)*12
        obj.matrix.set(...frames.subarray(i,i+12),0,0,0,1)
        obj.matrixWorldNeedsUpdate=true
      })
      path.geometry.setDrawRange(0,k+1)
      const event=m.events.find(x=>t>=x.time)
      events.forEach((obj,i)=>obj.visible=t>=m.events[i].time)
      const selected=m.exposures.find(e=>e.time<=t&&t<e.time+1.5)
      updateDepth()
      fan.material.opacity=selected?1:.45
      shots.forEach((v,i)=>v.geometry.setDrawRange(0,t>=m.exposures[i].time+1.5?m.exposures[i].count:0))
      put('message',event?event.kind+' · '+event.parts.join(' / '):selected?'MR130 exposure · 2,448 × 2,048':t>=end-.01?m.status:'Rover · '+m.track[k][3])
      put('caption',m.fixed_s+' s fixed before drive · '+m.wrist.toLocaleString()+' accepted wrist points total · FOV guides: P40 (scaled), S300 270° / 240° navigation, D435 inactive, MR130 0.8–2.7 m')
      last=k
    }
    put('time',t.toFixed(1)+' / '+end.toFixed(1)+' s')
    $('seek').value=t
    controls.update();renderer.render(scene,camera);requestAnimationFrame(render)
  }
  target(false);requestAnimationFrame(render)
}
boot().catch(e=>{put('message','Unable to load local replay');put('status',e.message)})

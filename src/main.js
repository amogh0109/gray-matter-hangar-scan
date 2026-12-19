import {createScene} from './scene.js';
import {createIcons,ScanLine,BookOpen,ArrowUpRight,Download,Layers,ChevronDown,Box,Grid2x2,Focus,ScatterChart,Play,Pause,RotateCcw,SkipForward,X} from 'lucide';
import {marked} from 'marked';
import DOMPurify from 'dompurify';
import brief from '../CHALLENGE.md?raw';
import {SlidersHorizontal} from 'lucide';

const $=s=>document.querySelector(s);
const icons={ScanLine,BookOpen,ArrowUpRight,Download,Layers,ChevronDown,Box,Grid2x2,Focus,ScatterChart,Play,Pause,RotateCcw,SkipForward,X};
const refreshIcons=()=>createIcons({icons:{...icons,SlidersHorizontal}});
refreshIcons();
$('article').innerHTML=DOMPurify.sanitize(marked.parse(brief));
$('article').querySelectorAll('a').forEach(a=>{a.target='_blank';a.rel='noopener'});
$('#brief').onclick=()=>$('dialog').showModal();
$('#close').onclick=()=>$('dialog').close();
$('#settings').onclick=()=>$('#runPanel').showModal();
$('#dismiss').onclick=()=>$('#runPanel').close();
$('#simulate').hidden=!import.meta.env.DEV;
$('#simulate').onsubmit=async e=>{
  e.preventDefault();
  const button=$('#runScan');
  button.disabled=true;
  $('#progress').textContent='Tracing rays and measuring the new cloud…';
  try{
    const params=new URLSearchParams({hz:$('#hz').value,seed:$('#seed').value});
    const r=await fetch('/api/scan?'+params,{method:'POST',headers:{'X-Scan-Lab':'1'}});
    const result=await r.json();
    if(!result.ok)throw Error(result.message||'Cannot start the simulator');
    location.reload();
  }catch(err){$('#progress').textContent=err.message;button.disabled=false}
};
async function showSummary(run){
  $('#seed').value=run.seed;
  $('#hz').value=run.scanner.profileHz;
  const item=(name,value)=>{
    const row=document.createElement('div'),v=document.createElement('b');
    v.textContent=value;row.append(name,v);$('#stats').append(row);
  };
  item('Simulated duration',format(run.duration));
  item('Planned distance',run.plannedDistanceM.toFixed(1)+' m');
  item('Recorded points',run.pointCount.toLocaleString('en-US'));
  const metrics=await get('/run/metrics.json','json').catch(()=>null);
  if(metrics?.points.total===run.pointCount){
    item('Coverage at 3 mm',metrics.coverage['3mm'].percent.toFixed(4)+'%');
    item('Coverage at 100 mm',metrics.coverage['100mm'].percent.toFixed(2)+'%');
    item('RMS error (accepted)',metrics.points.rms_point_to_mesh_mm?.toFixed(2)+' mm');
    item('Surface samples',metrics.samples.toLocaleString('en-US'));
  }
}
const format=t=>[Math.floor(t/60),Math.floor(t%60)].map(x=>String(x).padStart(2,'0')).join(':');
async function get(path,kind){
  const r=await fetch(path,{cache:'no-store'});
  if(!r.ok||r.headers.get('content-type')?.includes('text/html'))throw Error('Run the simulator to generate '+path);
  return r[kind]();
}
async function start(){
  const lab=await createScene($('#scene'));
  const options=$('#options');
  for(const name in lab.layers){
    const label=document.createElement('label');
    const check=document.createElement('input');
    check.type='checkbox';check.checked=lab.layers[name];
    check.onchange=()=>{lab.layers[name]=check.checked;lab.update()};
    label.append(check,name);options.append(label);
  }
  document.addEventListener('click',event=>{
    if(event.target.closest('#layers'))options.hidden=!options.hidden;
    else if(!event.target.closest('#options'))options.hidden=true;
    $('#layers').setAttribute('aria-expanded',String(!options.hidden));
  });
  document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>{
    $('.active').classList.remove('active');b.classList.add('active');
    lab.focus(b.dataset.view);
  });
  let playing=false,elapsed=0,last=performance.now(),data;
  const play=$('#play'),time=$('#time');
  function setPlaying(on){
    playing=on;
    play.innerHTML=on?'<i data-lucide="pause"></i>':'<i data-lucide="play"></i>';
    play.setAttribute('aria-label',on?'Pause':'Play');refreshIcons();
    $('#status').textContent=on?'Scanning':elapsed>=data.duration?'Complete':'Paused';
  }
  function seek(t){
    elapsed=Math.max(0,Math.min(t,data.duration));
    if(playing&&elapsed===data.duration)setPlaying(false);
    let lo=0,hi=data.frames.length;
    while(lo+1<hi){
      const mid=(lo+hi)>>1;
      if(data.frames[mid].t<=elapsed)lo=mid;else hi=mid;
    }
    lab.seek(lo);
    $('#points').textContent=data.frames[lo].end.toLocaleString('en-US')+' points';
    $('#clock').textContent=format(elapsed)+' / '+format(data.duration);
    time.value=Math.round(elapsed/data.duration*10000);
  }
  function loop(now){
    if(playing)seek(elapsed+Math.min(now-last,250)*parseInt($('#speed').value)/1000);
    last=now;lab.draw();requestAnimationFrame(loop);
  }
  requestAnimationFrame(loop);
  $('#loading').hidden=true;
  const [run,buffer]=await Promise.all([get('/run/scan.json','json'),get('/run/points.bin','arrayBuffer')]);
  data=run;
  showSummary(data);
  lab.setScan(data,buffer);
  $('#robotName').textContent=data.robot+'  ·  '+data.sensor;
  $('#export').hidden=false;
  play.disabled=false;time.disabled=false;
  play.onclick=()=>{if(elapsed>=data.duration)seek(0);setPlaying(!playing)};
  $('#reset').onclick=()=>{seek(0);setPlaying(false)};
  $('#end').onclick=()=>{seek(data.duration);setPlaying(false)};
  time.oninput=()=>{seek(data.duration*time.value/10000);setPlaying(false)};
  document.addEventListener('keydown',e=>{
    if(e.code==='Space'&&e.target===document.body){e.preventDefault();play.click()}
  });
  seek(data.duration*.18);setPlaying(false);
}
const params=new URLSearchParams(location.search);
const test=params.get('test');
(test?import('./challenges.js').then(m=>m.startChallenge(test)):
  params.has('fixed')?import('./fixed.js').then(m=>m.startFixed()):start()).catch(error=>{
  $('#loading').hidden=false;
  $('#loading').textContent=error.message;
  if($('#status'))$('#status').textContent='Unavailable';
  console.error(error);
});

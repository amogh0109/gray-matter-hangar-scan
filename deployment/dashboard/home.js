const input=document.getElementById('file'), drop=document.getElementById('drop'), send=document.getElementById('send');
const info=document.getElementById('file-info'), message=document.getElementById('message');
let file=null;
function choose(candidate){
  file=candidate||null;
  const valid=file&&file.name.toLowerCase().endsWith('.stl')&&file.size>=84&&file.size<=96*1024*1024;
  send.disabled=!valid;
  info.textContent=file?`${file.name} · ${(file.size/1048576).toFixed(2)} MiB`:'No file selected';
  message.textContent=file&&!valid?'Select an STL between 84 bytes and 96 MiB.':'';
}
input.addEventListener('change',()=>choose(input.files[0]));
for(const event of ['dragover','dragenter'])drop.addEventListener(event,e=>{e.preventDefault();drop.classList.add('drag')});
drop.addEventListener('dragleave',()=>drop.classList.remove('drag'));
drop.addEventListener('drop',e=>{e.preventDefault();drop.classList.remove('drag');choose(e.dataTransfer.files[0])});
send.onclick=()=>{
  if(!file)return;send.disabled=true;message.textContent='Uploading object…';
  const bar=document.getElementById('progress-bar');document.getElementById('upload-progress').style.display='block';
  const request=new XMLHttpRequest();request.open('POST','new');request.upload.onprogress=e=>{if(e.lengthComputable)bar.style.width=`${100*e.loaded/e.total}%`};
  request.onload=()=>{try{const result=JSON.parse(request.responseText);if(request.status!==202)throw Error(result.message||'Upload held');location.href=result.url}catch(e){message.textContent=e.message;send.disabled=false}};
  request.onerror=()=>{message.textContent='Connection interrupted. Retry your upload.';send.disabled=false};request.send(file);
};

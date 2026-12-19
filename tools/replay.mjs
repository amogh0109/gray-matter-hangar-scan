import {execFile} from 'node:child_process';
import {promisify} from 'node:util';
import {copyFile,mkdir,rename} from 'node:fs/promises';
import {fileURLToPath} from 'node:url';
import path from 'node:path';
const root=fileURLToPath(new URL('../',import.meta.url));
const run=promisify(execFile);
function python(env) {
  return path.join(root,'.venv-'+env,process.platform==='win32'?'Scripts/python.exe':'bin/python');
}
export async function replay(hz=40/17,seed=787) {
  if(![1,2,40/17,4].includes(hz)||!Number.isInteger(seed)||seed<0||seed>999999)throw Error('Invalid scan settings');
  const opts={cwd:root,timeout:120000,windowsHide:true};
  const dir=path.join(root,'public/run');
  const stage=path.join(root,'analysis/.staging');
  await mkdir(dir,{recursive:true});
  await mkdir(stage,{recursive:true});
  const result=await run(python('sim'),['sim/run.py','--hz',String(hz),'--seed',String(seed),'--output',stage],opts);
  console.log(result.stdout);
  const report=await run(python('analysis'),['analysis/evaluate.py','--cloud',path.join(stage,'scan.ply')],opts);
  console.log(report.stdout);
  await copyFile(path.join(root,'analysis/metrics.json'),path.join(dir,'metrics.json'));
  for(const file of ['scan.ply','points.bin','scan.json'])await rename(path.join(stage,file),path.join(dir,file));
}
if(process.argv[1]===fileURLToPath(import.meta.url)){
  await replay(...process.argv.slice(2).map(Number));
}

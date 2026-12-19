// Stream the existing nine-station cloud and S10 measurements as one binary
// PLY. Materializing all four combinations would repeat several GB of data.
import {createReadStream} from 'node:fs';
import {readFile,stat} from 'node:fs/promises';
import {pipeline} from 'node:stream/promises';
import path from 'node:path';
import {fileURLToPath} from 'node:url';

const root=fileURLToPath(new URL('../',import.meta.url));
export function bottomPly(server){
  server.middlewares.use(async(req,res,next)=>{
    const match=/^\/fixed\/(raised\/)?(refined\/)?roof\/bottom\/scan\.ply$/.exec(req.url.split('?')[0]);
    if(!match||!['HEAD','GET'].includes(req.method))return next();
    try{
      const [,up='',resolution='']=match;
      const base=path.join(root,'public/fixed',up,resolution,'roof');
      const src=path.join(base,'scan.ply');
      const station=path.join(root,'analysis/.staging/bottom',resolution,'10.bin');
      const results=JSON.parse(await readFile(path.join(base,'bottom/results.json'),'utf8'));
      const total=results.stations.reduce((n,s)=>n+s.points,0);
      const extra=results.stations.at(-1).points;
      const offset=(await stat(src)).size-12*(total-extra);
      if(offset<=0||offset>1024||(await stat(station)).size!==12*extra)throw Error('Incorrect scan sizes');
      const header=Buffer.from('ply\nformat binary_little_endian 1.0\ncomment metres Z up\nelement vertex '+total+'\nproperty float x\nproperty float y\nproperty float z\nend_header\n');
      res.setHeader('Content-Type','application/octet-stream');
      res.setHeader('Content-Disposition','attachment; filename="787-faro-10.ply"');
      res.setHeader('Content-Length',header.length+12*total);
      if(req.method==='HEAD')return res.end();
      async function* chunks(){
        yield header;
        yield* createReadStream(src,{start:offset,highWaterMark:1024*1024});
        yield* createReadStream(station,{highWaterMark:1024*1024});
      }
      await pipeline(chunks(),res);
    }catch(err){
      if(!res.headersSent&&!res.destroyed)next(err);
      else res.destroy();
    }
  });
}

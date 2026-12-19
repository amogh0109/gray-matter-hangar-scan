import {defineConfig} from 'vite';
import {replay} from './tools/replay.mjs';
import {readFile} from 'node:fs/promises';
import {bottomPly} from './tools/bottom-ply.mjs';

export default defineConfig({
  server:{watch:{ignored:['**/.venv*/**','**/public/run/**','**/analysis/metrics.json']}},
  plugins:[{name:'floor-center-export',configureServer:bottomPly,configurePreviewServer:bottomPly},{
    name:'local-scan',
    configureServer(server) {
      let busy=false;
      // Outputs may appear after startup. Vite snapshots public files on startup
      // and we deliberately suppress reloads while the simulator writes a run.
      server.middlewares.use('/run',async(req,res,next)=>{
        const file=req.url.split('?')[0];
        if(!['/scan.json','/metrics.json','/scan.ply','/points.bin'].includes(file))return next();
        try{
          const body=await readFile('public/run'+file);
          res.setHeader('Content-Type',file.endsWith('.json')?'application/json':'application/octet-stream');
          res.setHeader('Cache-Control','no-store');
          res.end(body);
        }catch(e){
          if(e.code!=='ENOENT')return next(e);
          res.statusCode=404;res.end();
        }
      });
      server.middlewares.use('/api/scan',async(req,res)=>{
        res.setHeader('Content-Type','application/json');
        const origin='http://'+req.headers.host;
        if(req.method!=='POST'||!['http://127.0.0.1:5173','http://localhost:5173'].includes(origin)
           ||req.headers.origin!==origin||req.headers['x-scan-lab']!=='1'){
          res.statusCode=403;return res.end('{}');
        }
        if(busy){res.statusCode=409;return res.end(JSON.stringify({message:'A scan is already running.'}))}
        busy=true;
        try{
          const params=new URL(req.url,origin).searchParams;
          await replay(Number(params.get('hz')),Number(params.get('seed')));
          res.end('{"ok":true}');
        }catch(e){
          console.error(e);res.statusCode=500;
          res.end(JSON.stringify({message:'Scan failed. See the dev server log for details.'}));
        }finally{busy=false}
      });
    }
  }]
});

"""Loopback read-only viewer for the bounded R14 continuation."""
import argparse
import json
from http.server import ThreadingHTTPServer
from pathlib import Path
import threading
from urllib.parse import urlsplit

from .r10_web import Service, HERE
from .r08_capture import digest,require


class Replay(Service):
    def do_GET(self):
        if not self.valid():
            return self.reply(403,{})
        path=urlsplit(self.path).path
        out=self.server.out
        if path=='/':
            html=(HERE/'r08.html').read_text(encoding='utf8').replace(
                '08 &nbsp; / &nbsp; ENGINEERING TRIAL','14 &nbsp; / &nbsp; SHORT MEASURED FOOTPRINT TRIAL')
            html=html.replace('href="/merged.ply">Merged PLY','href="/mobile.ply">New wrist PLY')
            return self.binary(html.encode(),'text/html; charset=utf-8')
        if path=='/assessment.json':
            return self.binary((out/'continuation-assessment.json').read_bytes(),'application/json')
        return super().do_GET()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('job',type=Path)
    p.add_argument('--port',type=int,default=5211)
    a=p.parse_args()
    out=a.job.resolve(strict=True)
    score=json.loads((out/'continuation-assessment.json').read_bytes())
    manifest=out/'continuation-manifest.json'
    require(digest(manifest)==score['continuation_manifest_sha256'],'Changed offline assessment scope')
    require(digest(out/'motion/fusion.json')==score['new_fusion_sha256'],'Changed new registered evidence')
    with ThreadingHTTPServer(('127.0.0.1',a.port),Replay) as server:
        server.out=out;server.allow_upload=False;server.cache=None;server.powered_config=None
        server.gate=threading.Lock()
        server.note=('R14 actual new wrist replay. Complete staged independent union: '
                     f'{score["merged"]["coverage"]["3mm"]["percent"]:.4f}% / 3 mm, '
                     f'{score["merged"]["coverage"]["100mm"]["percent"]:.4f}% / 100 mm. '
                     '3 new wrist views shown; prior wrist captures included only in aggregate offline score.')
        print(f'http://127.0.0.1:{a.port}/',flush=True)
        server.serve_forever()


if __name__=='__main__':
    main()

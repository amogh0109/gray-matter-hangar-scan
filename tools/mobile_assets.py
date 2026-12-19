"""Fetch pinned vendor assets for the local myAGV + myCobot motion study."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import xml.etree.ElementTree as ET
import urllib.request
import hashlib
import json

out=Path(__file__).resolve().parents[1]/'public/mobile'
out.mkdir(exist_ok=True)
sources={
    'agv':('myagv_ros2','239c90e0bbb1f4d3ad285f533d61d3cd0dc7f829','myagv_description/urdf/myAGV.urdf'),
    'arm':('mycobot_ros','8a2347b5db17d46b4955546fa862c61b61bcc035','mycobot_description/urdf/mycobot_280_pi/mycobot_280_pi.urdf')
}
def fetch(spec):
    name,url=spec
    path=out/name
    if not path.exists():
        with urllib.request.urlopen(url,timeout=35) as r:
            data=r.read()
            if not data or data.startswith(b'<!doctype'): raise ValueError(name)
            path.write_bytes(data)
    return dict(filename=name,source=url,sha256=hashlib.sha256(path.read_bytes()).hexdigest())
jobs=[]
for tag,(repo,commit,urdf) in sources.items():
    base=f'https://raw.githubusercontent.com/elephantrobotics/{repo}/{commit}/'
    filename=Path(urdf).name
    fetch((filename,base+urdf))
    jobs.extend([(filename,base+urdf),(tag+'-LICENSE.txt',base+'LICENSE')])
    for node in ET.parse(out/filename).iter('mesh'):
        path=node.attrib['filename'].removeprefix('package://')
        jobs.append((Path(path).name,base+path))
with ThreadPoolExecutor(max_workers=4) as pool:
    data=list(pool.map(fetch,dict.fromkeys(jobs)))
(out/'assets.json').write_text(json.dumps(data,indent=2))
for item in data: print(item['filename'],(out/item['filename']).stat().st_size)

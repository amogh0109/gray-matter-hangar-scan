"""Run a real POST through an isolated loopback worker. No replay fallback."""
import argparse
from hashlib import sha256
from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import time
from urllib.request import Request, urlopen


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--object",type=Path,help="Full, potentially long, native upload")
    cli.add_argument("--mobile-profile",default="rbkairos-safety-d435f")
    cli.add_argument("--depth-noise-profile",choices=("legacy","d435f-envelope-v1"),default="legacy")
    args=cli.parse_args()
    os.environ["GRAYMATTER_LAYOUT"]="trial-p40-gst"
    from rebuild import web, runner, split_storage
    from rebuild.scene_layout import stations
    import trimesh
    if args.object:
        runner.check_source(args.object)
        body=args.object.read_bytes()
    else:
        # Deliberate placement conflict. Real physics must stop before acquisition.
        center=stations()[0]["xyz"]
        body=trimesh.creation.box([.32,.32,.54]).apply_translation(center).export(file_type="stl")
    with ThreadingHTTPServer(("127.0.0.1",0),web.Handler) as server:
        server.mobile_profile=args.mobile_profile
        server.depth_noise_profile=args.depth_noise_profile
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        base="http://127.0.0.1:"+str(server.server_port)
        def get(name):
            with urlopen(base+name, timeout=60) as r:
                return r.read()
        try:
            for url in ("/","/viewer.js","/hangar.stl","/p40-gst.bin","/rover.bin","/three.module.js"):
                assert get(url)
            config=json.loads(get("/guides.json"))
            assert config["layout"]=="trial-p40-gst" and len(config["stations"])==16
            assert config["mobile_profile"]==args.mobile_profile
            assert config["mobile_profiles"][args.mobile_profile]==runner.mobile_settings(args.mobile_profile)
            assert config["depth_noise_profile"]==args.depth_noise_profile
            req=Request(base+"/scan",body,{"Content-Type":"application/octet-stream","X-Profile":"1/1","X-Mobile-Profile":args.mobile_profile,"X-Depth-Noise-Profile":args.depth_noise_profile})
            with urlopen(req,timeout=45) as response:
                assert response.status==202
                key=json.load(response)["key"]
            print("Upload accepted",base+"/?run="+key,flush=True)
            path="/runs/"+key+"/"
            folder=runner.storage("1/1")/key
            live=[]
            prev=None
            while True:
                state=json.loads(get(path+"status.json"))
                msg=(state["message"],state.get("route",{}).get("replans"))
                if msg!=prev:
                    print(msg,flush=True)
                    prev=msg
                if state["state"]!="working":
                    break
                frame=state.get("camera")
                if frame and not state.get("camera_closed") and (not live or frame["file"]!=live[-1]["file"]):
                    buf=get(path+"camera/"+frame["file"])
                    assert buf.startswith(b"\xff\xd8") and buf.endswith(b"\xff\xd9")
                    live.append(dict(frame,sha256=sha256(buf).hexdigest()))
                time.sleep(1)
            if state["state"]!="done":
                raise RuntimeError(state)
            with web.BUSY:
                assert not (runner.local_cache()/(key+".stl")).exists()
            summary=json.loads(get(path+"summary.json"))
            scan=json.loads(get(path+"run.json"))
            receipt=json.loads(get(path+"request.json"))
            assert scan["mobile_profile"]==summary["mobile_profile"]==receipt["mobile_profile"]==args.mobile_profile
            assert all(record.get("depth_noise_profile","legacy")==args.depth_noise_profile for record in (scan,summary,receipt))
            assert receipt["upload_sha256"]==sha256(body).hexdigest() and not receipt["resume"]
            assert receipt["endpoint"]=="/scan" and receipt["progress"]
            assert receipt["source_manifest_sha256"]==runner.digest(runner.ROOT/"files.json")
            result={"key":key,"request":"POST /scan","upload_sha256":sha256(body).hexdigest(),
                    "live_checks":len(live),"collisions":scan["collisions"]}
            if not args.object:
                assert summary["stopped"] and scan["collisions"]
                assert any("object" in e["parts"] for e in scan["collisions"])
                assert not any(split_storage.output(folder,f).exists() for f in ("scan.ply","mobile.json","merged.ply"))
            else:
                assert scan["profile"]=="1/1" and scan["acquisition"]["stride"]==1
                assert not summary.get("fixed_stage") and not summary.get("motion_refreshed_from")
                assert summary["points"]+summary["mobile_points"]==summary["merged_points"]
                for frame in live:
                    assert runner.digest(folder/"camera"/frame["file"])==frame["sha256"]
                (folder/"http-check.json").write_text(json.dumps(live,indent=2))
                with urlopen(base+path+"merged.ply",timeout=90) as f:
                    result["merged_bytes"]=int(f.headers["Content-Length"])
                    h=sha256()
                    while block:=f.read(2**20):
                        h.update(block)
                assert h.hexdigest()==summary["merged_sha256"]
                result["merged_sha256"]=h.hexdigest()
            (folder/"upload-check.json").write_text(json.dumps(result,indent=2))
            print("Verified",key,len(scan["collisions"]),"contact events",len(live),"live samples")
        finally:
            server.shutdown()
            thread.join()


if __name__=="__main__":
    main()

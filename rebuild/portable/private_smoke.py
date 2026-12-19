"""Verify one real placement-stop upload against a local private listener only."""
import argparse
from hashlib import sha256
from http.client import HTTPConnection
import json
import time
import trimesh
from rebuild.scene_layout import stations


def check(port):
    def request(path,want,body=None,cookie=None):
        headers={"Origin":f"http://127.0.0.1:{port}","X-Scan-Lab":"1","Content-Type":"application/octet-stream"}
        if cookie:
            headers["Cookie"]=cookie
        conn=HTTPConnection("127.0.0.1",port,timeout=30)
        try:
            conn.request("GET" if body is None else "POST",path,body=body,headers=headers)
            with conn.getresponse() as r:
                if r.status!=want:
                    raise RuntimeError(f"HTTP {r.status} instead of {want}")
                if r.status==204:
                    return r.getheader("Set-Cookie").split(";")[0]
                return json.loads(r.read())
        finally:
            conn.close()

    if request("/readyz",200)["state"]!="ready":
        raise RuntimeError("Capacity unavailable")
    guide=request("/guides.json",200)
    layout=stations("trial-p40-gst")
    if not guide.get("private") or guide["stations"]!=layout or guide["mobile_profile"]!="rbkairos-safety-d435f":
        raise RuntimeError("Require the original private Safety configuration")
    body=trimesh.creation.box([.32,.32,.54]).apply_translation(layout[0]["xyz"]).export(file_type="stl")
    handle=request("/scan",202,body)
    suffix="/runs/"+handle["key"]+"/"
    request(suffix+"status.json",404)
    cookie=request("/access",204,handle["handle"].encode("ascii"))
    def get(name):
        return request(suffix+name,200,cookie=cookie)
    deadline=time.monotonic()+120
    while time.monotonic()<deadline:
        state=get("status.json")
        if state["state"]=="done":
            break
        if state["state"]!="working":
            raise RuntimeError(state["message"])
        time.sleep(.75)
    else:
        raise TimeoutError("Placement conflict did not resolve")
    receipt,summary,scan=map(get,("request.json","summary.json","run.json"))
    if any(x.get("depth_noise_profile","legacy")!=guide["depth_noise_profile"] for x in (receipt,scan,summary)):
        raise ValueError("Unexpected camera model in placement receipt")
    if not (receipt["upload_sha256"]==sha256(body).hexdigest() and receipt["profile"]=="1/1"
            and receipt["mobile_profile"]=="rbkairos-safety-d435f" and not receipt["resume"]
            and summary["stopped"] and summary["points"]==0
            and any("object" in event["parts"] for event in scan["collisions"])):
        raise ValueError("Incomplete placement-stop evidence")
    request(suffix+"merged.ply",404,cookie=cookie)
    return dict(job=handle["key"],depth_noise_profile=guide["depth_noise_profile"],post=202,without_access=404,access=204,
                verified_receipt=True,contacts=len(scan["collisions"]),
                points=summary["points"],ready_after=request("/readyz",200)["state"])


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port",type=int,default=5188)
    print(json.dumps(check(cli.parse_args().port),indent=2))

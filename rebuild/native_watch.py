"""Read-only station receipts during a streamed fixed pass. No scene access."""
import argparse
import json
from pathlib import Path
import time

from .runner import digest,read_json
from .scene_layout import stations


def monitor(out,ids,timeout=2400):
    start=time.monotonic()
    receipts=out/"station-receipts"
    receipts.mkdir(exist_ok=True)
    offset=0
    for sid in ids:
        name=f"S{sid:02}"
        index=out/"evidence"/(name+".npz")
        kept=out/"evidence"/(name+".bin")
        candidate=out/".measured"/(name+".candidate")
        # The single-raster writer removes the candidate only AFTER closing the
        # station's bin. Do not touch scan.ply.part or read candidate records.
        while not (kept.exists() and not candidate.exists()):
            if time.monotonic()-start>timeout:
                raise TimeoutError("No closed station within the monitoring window")
            time.sleep(1)
        size=kept.stat().st_size
        if size%8:
            raise ValueError("Incomplete ray record")
        data=dict(id=sid,offset=offset,points=size//8,sha256={
            "evidence/"+p.name:digest(p) for p in (index,kept)})
        offset+=size//8
        tmp=receipts/(name+".tmp")
        tmp.write_text(json.dumps(data,indent=2),encoding="utf8")
        tmp.replace(receipts/(name+".json"))
        print(name,size//8,flush=True)
    while not (out/"fixed-stage.json").exists():
        if time.monotonic()-start>timeout:
            raise TimeoutError("No fixed manifest")
        time.sleep(1)
    hashes=read_json(out/"fixed-stage.json")["sha256"]
    scan=read_json(out/"run.json")
    for station in scan["stations"]:
        data=read_json(receipts/f"S{station['id']:02}.json")
        if (any(data[k]!=station[k] for k in ("id","offset","points"))
            or any(hashes[k]!=v for k,v in data["sha256"].items())):
            raise ValueError("Receipt mismatch")
    if offset!=scan["points"] or ids!=scan["installed_ids"]:
        raise ValueError("Unexpected station set")
    print("Reconciled with fixed manifest",offset,flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory",type=Path)
    cli.add_argument("--layout",required=True)
    args=cli.parse_args()
    monitor(args.directory,[s["id"] for s in stations(args.layout)])

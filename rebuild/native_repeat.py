"""Diagnostic one-head trials, separate fresh batteries. No measurements fed to any other run."""
from pathlib import Path
import json
import time
import argparse
from .runner import AIRCRAFT,check_source,digest,storage,read_json
from .scene_layout import ROOT
from .native import run_native

def trial_set(source, parent):
    check_source(source)
    spec=read_json(ROOT/"trial-upright.json")
    original=next(s for s in spec["stations"] if s["id"]==9)
    opposite=dict(original,xyz=spec["alternative_sites_for_separate_preinstalled_trials_only"][0])
    parent.mkdir(exist_ok=False)
    for tag,location,sequence in (("initial",original,0),("repeat",original,1),("opposite",opposite,1)):
        out=parent/tag
        print(tag,flush=True)
        result=run_native(source,out,placements=[location],sequence=sequence)
        diag=dict(case=tag,source_configuration="research/industrial/trial-upright.json",
                  condition="One upright head and fresh pack. Isolated diagnostic only. No in-run relocation.",
                  capture_sequence=sequence,points=result["points"],sha256=digest(out/"scan.ply"))
        (out/"diagnostic.json").write_text(json.dumps(diag,indent=2),encoding="utf8")
        print(diag,flush=True)

if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory",type=Path)
    cli.add_argument("--source",type=Path,default=AIRCRAFT)
    args=cli.parse_args()
    trial_set(args.source,args.directory)


"""Initial plan in a fresh interpreter with only registered measurements.

The audit hook is a regression tripwire for accidental file reads, not a
security sandbox. The parent's scene, upload argument and random seed are
never passed into this process. No simulator module is required.
"""
import json
import os
from pathlib import Path
import subprocess
import sys


def planner_metadata(scan):
    acq=scan.get("acquisition",{})
    return dict(model=scan.get("model"),acquisition={
        k:acq[k] for k in ("noise","fixture_margin_m","support_check") if k in acq},
        stations=[{k:s[k] for k in ("id","xyz","points","planeRmsM") if k in s}
                  for s in scan["stations"]])


def propose(cloud,scan,out):
    """Create a same-volume alias of the immutable PLY without copying bytes."""
    folder=out/"planner"
    folder.mkdir()
    (folder/"scan.ply").hardlink_to(cloud)
    (folder/"run.json").write_text(json.dumps(planner_metadata(scan),allow_nan=False),encoding="utf8")
    env={k:v for k,v in os.environ.items() if not k.upper().startswith(("GRAYMATTER_","GMR_","PYTHONPATH"))}
    env.update(PYTHONNOUSERSITE="1",PYTHONDONTWRITEBYTECODE="1",OPENBLAS_NUM_THREADS="1")
    subprocess.run([sys.executable,"-B","-m","rebuild.planning_gate",str(folder.resolve())],
                   cwd=Path(__file__).resolve().parents[1],check=True,env=env)
    for name in ("mobile_map.npz","mobile.json"):
        (folder/name).rename(out/name)


def plan_worker(folder):
    from .mobile import plan
    inputs={"scan.ply","run.json"}
    outputs={"mobile_map.tmp","mobile.tmp"}
    files=set()
    cfg=Path(__file__).with_name("sensors.json")
    def audit(event,args):
        if event!="open" or not isinstance(args[0],(str,bytes)):
            return
        path=Path(os.fsdecode(args[0])).absolute()
        if path.suffix.lower() in (".py",".pyc",".pyd",".dll"):
            return
        if path==cfg:
            files.add("sensors.json")
            return
        if path.parent!=folder or path.name not in inputs|outputs:
            raise PermissionError("Unexpected planning file: "+path.name)
        if path.name in inputs:
            if args[2] & (os.O_RDWR|os.O_WRONLY|os.O_TRUNC|os.O_CREAT):
                raise PermissionError("Planning input is immutable")
            files.add(path.name)
    sys.addaudithook(audit)
    report=plan(folder/"scan.ply",folder)
    banned=("mujoco","warp","rebuild.mobile_physics","rebuild.engine_scene","rebuild.scene_layout")
    if any(m in sys.modules for m in banned) or not inputs.issubset(files):
        raise RuntimeError("Unexpected planner imports or missing measured inputs")
    print(f"Measured-only plan verified. Inputs {sorted(files)}, aims {len(report['stops'])}",flush=True)


if __name__=="__main__":
    plan_worker(Path(sys.argv[1]).resolve())

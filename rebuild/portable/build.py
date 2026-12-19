"""Build an allowlisted P40 source package, independent of checkout metadata."""
from pathlib import Path
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED
import argparse
import json
import hashlib
import re

ROOT = Path(__file__).resolve().parents[2]


def package(dest):
    items={}
    def include(path, name=None):
        assert path.resolve().is_relative_to(ROOT)
        items[name or path.relative_to(ROOT).as_posix()]=path.read_bytes()
    src=ROOT/"rebuild"
    modules="""__init__ app desktop display energy energy_trial_tests energy_runtime energy_tests energy_evidence energy_evidence_tests engine engine_contacts
        engine_registration engine_scene engine_tests export_run fixed_mesh hardware mobile mobile_clearance
        mobile_explore mobile_gaps mobile_physics mobile_profiles mobile_rig mobile_scan mobile_scan_bundle
        mobile_scan_bundle_tests mobile_scan_continuity mobile_scan_evidence mobile_scan_refine mobile_scan_registration
        mission_report test_mission_report mobile_scan_envelope mobile_scan_envelope_tests mobile_scan_sensor mobile_scan_tests mobile_scan_warp mobile_scan_windows mobile_sweep mobile_sweep_audit
        mobile_sweep_tests mobile_tests merged_stream test_merged_stream native native_buffers native_sensor native_stream p40_trial planning_gate
        private_service robot_camera runner scene_layout service_jobs split_storage test_split_storage test_hardware test_integration test_native
        test_private_service test_release test_robot_camera verify_bundle verify_replay web"""
    for module in modules.split():
        include(src/(module+".py"))
    from rebuild.mobile_scan_sensor import from_report
    envelope=from_report(dict(mobile_profile="rbkairos-safety-d435f",
                              depth_noise_profile="d435f-envelope-v1"),replay=True)
    items["rebuild/depth-envelope-v1.json"]=json.dumps(envelope,allow_nan=False,sort_keys=True,
                                                        separators=(",",":")).encode()
    if items["rebuild/depth-envelope-v1.json"]!=(src/"depth-envelope-v1.json").read_bytes():
        raise ValueError("Depth envelope snapshot is stale")
    for name in ("index.html","viewer.js","onboard.js","style.css","requirements.txt",
                 "mobile_config.json","sensors.json","energy_config.json","energy_evidence_template.json"):
        include(src/name)
    for name in ("bootstrap.py","health.py","check_annex.py","HARDWARE.md","smoke.py","private_smoke.py","win311.lock","BOUNDARY.md","DEPLOYMENT.md","check_package.py","Caddyfile.example","watch.py"):
        include(src/"portable"/name)
    include(src/"portable"/"README.md","README.md")
    for name in ("RULES.md","CHALLENGE.md"):
        include(ROOT/name)
    items["RULES.md"]=items["RULES.md"].replace(b"Supplied by Amogh on",b"Supplied on").replace(b"[project requirements](AGENTS.md)",b"project requirements")
    industrial=ROOT/"research/industrial"
    from .check_annex import ANNEX,BOM,XACRO
    for name in ("safety-sensors-v2.json","hardware-evidence.json","cost-ledger-v2.json","cost-ledger.json","check_hardware.py"):
        include(ROOT/ANNEX/name)
    include(ROOT/BOM)
    for name in XACRO:
        include(src/"mobile_assets"/name)
    for doc in ("p40-energy.json","p40-control.json"):
        include(industrial/"p40-safety-2026-12-17"/doc)
    for name in ("p40-used.json","p40_mesh.py","p40_gst.py","p40_gst_checks.py",
                 "trial-p40.json","trial-p40-gst.json","trial-p40-gst-multi.json","trial-dense16.json"):
        include(industrial/name)
    include(ROOT/"public/challenges/die/die.stl")
    assets=src/"mobile_assets"
    for name in ("sources.json","robotnik_description-LICENSE.txt","robotnik_sensors-LICENSE.txt",
                 "rbkairos_chassis0.stl","rbkairos_chassis1.stl","rbkairos_top_cover.stl","s300.stl",
                 "kairos_mecanum_wheel_1.stl","kairos_mecanum_wheel_2.stl","vectornav_vn100.stl",
                 "intel_d4350.stl","intel_d4351.stl"):
        include(assets/name)
    three=ROOT/"node_modules/three"
    assert json.loads((three/"package.json").read_text())["version"]=="0.187.0"
    for name in ("LICENSE","build/three.module.js","build/three.core.js",
                 "examples/jsm/controls/OrbitControls.js","examples/jsm/loaders/STLLoader.js"):
        include(three/name,"vendor/three/"+name)
    for mode in ("web","desktop","private"):
        items[mode+".cmd"]=(
            '@echo off\r\nsetlocal\r\ncd /d "%~dp0"\r\n'
            f'py -3.11 -I -B rebuild\\portable\\bootstrap.py {mode} %*\r\n'
            +("exit /b %errorlevel%\r\n" if mode=="private" else "if errorlevel 1 pause\r\n")).encode("ascii")
    # Limit the future repository to this archive, preserving hash-pinned bytes on Windows.
    items[".gitattributes"]=b"* -text\n"
    items[".gitignore"]=("*\n!*/\n!/.gitignore\n!/files.json\n"+
        "".join("!/"+name+"\n" for name in sorted(items))+
        ".venv*/\n.rebuild-runs/\n__pycache__/\n.env*\n").encode("ascii")
    hashes={}
    for name,b in sorted(items.items()):
        if re.search(rb"(?i)(amogh|wyawahare|[a-z]:[\\/]users[\\/]|[a-z]:[\\/]graymatter-runs|[a-z]:[\\/]desktop[\\/])",b):
            raise ValueError(f"Local path in {name}")
        hashes[name]=hashlib.sha256(b).hexdigest()
    items["files.json"]=json.dumps(hashes,indent=2).encode()
    with ZipFile(dest,"x") as z:
        for name,b in sorted(items.items()):
            z.writestr(ZipInfo(name),b,compress_type=ZIP_DEFLATED,compresslevel=6)
    print(len(items),"entries",dest.stat().st_size,"bytes",hashlib.sha256(dest.read_bytes()).hexdigest())


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output",type=Path)
    package(cli.parse_args().output)

"""Offline release inventory check. Run in the extracted root before Git setup."""
from pathlib import Path
import json
import re
import sys

import importlib.util
spec=importlib.util.spec_from_file_location("bootstrap",Path(__file__).with_name("bootstrap.py"))
bootstrap=importlib.util.module_from_spec(spec)
spec.loader.exec_module(bootstrap)
ROOT,verify=bootstrap.ROOT,bootstrap.verify


def inspect():
    verify()
    module_spec=importlib.util.spec_from_file_location("check_annex",Path(__file__).with_name("check_annex.py"))
    annex=importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(annex)
    print(annex.check(ROOT))
    inventory=set(json.loads((ROOT/"files.json").read_text()))|{"files.json"}
    required={
        ".gitignore",".gitattributes","README.md","RULES.md","CHALLENGE.md",
        "web.cmd","private.cmd","desktop.cmd","rebuild/private_service.py",
        "rebuild/service_jobs.py","rebuild/merged_stream.py","rebuild/test_merged_stream.py","rebuild/split_storage.py","rebuild/test_split_storage.py","rebuild/runner.py","rebuild/engine.py",
        "rebuild/depth-envelope-v1.json","rebuild/energy_trial_tests.py","rebuild/mobile_scan_envelope_tests.py",
        "rebuild/mission_report.py","rebuild/test_mission_report.py","rebuild/mobile_scan_envelope.py",
        "rebuild/mobile.py","rebuild/mobile_scan.py","rebuild/energy.py","rebuild/energy_config.json",
        "rebuild/energy_evidence.py","rebuild/energy_evidence_tests.py","rebuild/energy_evidence_template.json",
        "rebuild/portable/DEPLOYMENT.md","rebuild/portable/private_smoke.py","rebuild/portable/win311.lock",
        "research/industrial/p40-safety-2026-12-17/p40-energy.json",
        "research/industrial/p40-safety-2026-12-17/p40-control.json",
        "rebuild/mobile_assets/robotnik_description-LICENSE.txt",
        "rebuild/mobile_assets/robotnik_sensors-LICENSE.txt","rebuild/mobile_assets/sources.json",
        "vendor/three/LICENSE","vendor/three/build/three.module.js",
    }
    required.update({annex.BOM,"rebuild/portable/check_annex.py","rebuild/portable/HARDWARE.md",
                     *(annex.ANNEX+"/"+n for n in ("check_hardware.py","safety-sensors-v2.json",
                           "hardware-evidence.json","cost-ledger-v2.json","cost-ledger.json")),
                     *("rebuild/mobile_assets/"+n for n in annex.XACRO)})
    if not required<=inventory:
        raise ValueError("Missing required release files")
    ignore=set((ROOT/".gitignore").read_text().splitlines())
    if not {"!/"+s for s in inventory}<=ignore or "*" not in ignore:
        raise ValueError("Git inclusion policy and manifest differ")
    if (ROOT/".gitattributes").read_bytes()!=b"* -text\n":
        raise ValueError("Git must preserve exact package bytes")
    total=0
    for name in inventory:
        p=ROOT/name
        if p.is_symlink() or p.stat().st_size>10*1024**2:
            raise ValueError("Unexpected link or large artifact")
        if any(s in name.lower() for s in (".env","credential","private_key","public/models/","analysis/",
                        "/history/","__pycache__", ".rebuild-runs",".venv")):
            raise ValueError("Unapproved artifact type")
        if name==annex.BOM or (name.startswith("rebuild/mobile_assets/") and p.name in annex.XACRO):
            # Only the exact reviewed PDF and signed-by-digest vendor inventory are allowed.
            total+=p.stat().st_size
            continue
        if p.suffix.lower() not in (".py",".md",".cmd",".json",".js",".html",".txt",".stl",".css",".lock",
                                    ".example","") or (p.suffix==".stl" and
                        name!="public/challenges/die/die.stl" and not name.startswith("rebuild/mobile_assets/")):
            raise ValueError("Unexpected file type")
        content=p.read_bytes()
        if re.search(rb"(?im)^(?:[ ]*(?:api[_-]?key|password|private[_-]?key|access[_-]?token)\s*[:=]\s*['\"][^'\"]{8,}|-----BEGIN [A-Z ]*PRIVATE KEY-----)|[a-z]:[\\/]users[\\/]",content):
            raise ValueError("Possible credential or machine-specific file reference")
        total+=len(content)
    pins=(ROOT/"rebuild/requirements.txt").read_text().splitlines()
    hashes=(ROOT/"rebuild/portable/win311.lock").read_text().splitlines()
    if not pins or sorted(l.split()[0] for l in hashes)!=sorted(pins) or not all(
            re.fullmatch(r"[\w.-]+==[\w.-]+ --hash=sha256:[0-9a-f]{64}",l) for l in hashes):
        raise ValueError("Wheel lock and dependency list disagree")
    if "--pristine" in sys.argv:
        files={p.relative_to(ROOT).as_posix() for p in ROOT.rglob("*") if p.is_file() and
               ".git" not in p.relative_to(ROOT).parts}
        if files!=inventory:
            raise ValueError("Extract into an empty directory. Extra files found.")
    print(f"Verified {len(inventory)} package files, {total} bytes, {len(pins)} wheel hashes")


if __name__=="__main__":
    inspect()

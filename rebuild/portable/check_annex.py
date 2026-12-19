"""Offline Safety annex inventory. Never invoked by measurement or control."""
import hashlib
import json
from pathlib import Path
import re
from urllib.parse import urlsplit

ROOT=Path(__file__).resolve().parents[2]
ANNEX="research/industrial/gst-audit-2026-12-17"
BOM="output/pdf/gray-matter-gst-bom-2026-12-17-v2.pdf"
XACRO=("rbkairos.urdf.xacro","rbkairos_base.urdf.xacro","rbkairos_body.urdf.xacro",
       "rbkairos_mecanum_wheel.urdf.xacro","sick_s300.urdf.xacro",
       "intel_realsense_d435.urdf.xacro","vectornav.urdf.xacro")


def require(condition,reason):
    if not condition:
        raise ValueError(reason)


def check(root=ROOT):
    root=Path(root).resolve()
    def local(name):
        path=root/name
        require(path.is_file() and not path.is_symlink() and path.resolve().is_relative_to(root),
                "Missing or external source "+name)
        return path
    def read(name):
        return json.loads(local(name).read_bytes())
    def digest(name):
        return hashlib.sha256(local(name).read_bytes()).hexdigest()

    offer=read(ANNEX+"/safety-sensors-v2.json")
    evidence=read(ANNEX+"/hardware-evidence.json")
    ledger=read(ANNEX+"/cost-ledger-v2.json")
    require(ledger["supersedes_pricing_only"]=="cost-ledger.json","Check pricing history")
    local(ANNEX+"/"+ledger["supersedes_pricing_only"])
    rows=offer["sensors"]
    require([r["qty"] for r in rows]==[16,1,2,1] and offer["sensor_total"]==20,"Sensor count")
    references=[r["trace"] for r in rows]+[offer["derived_controls"]["limits"]]
    targets=["p40","next_procurement_only","mobile_sensors/1","mobile_sensors/2","controller"]
    for ref,key in zip(references,targets):
        require(ref=="hardware-evidence.json#/"+key,"Unexpected hardware reference")
        node=evidence
        for token in key.split("/"):
            node=node[int(token)] if isinstance(node,list) else node[token]
        require(isinstance(node,dict) and node,"Unresolved "+key)
    for item in rows:
        url=urlsplit(item["datasheet_url"])
        require(url.scheme=="https" and url.hostname and not url.username,"Invalid technical reference")
    require(rows[0]["profile_path"]=="research/industrial/p40-used.json","Unexpected instrument path")
    p40=read(rows[0]["profile_path"])
    layout=read("research/industrial/trial-p40-gst.json")
    require([p["id"] for p in layout["stations"]]==rows[0]["ids"]==p40["station_ids"]
            and 10 not in rows[0]["ids"],"Station list")
    require(p40["profiles"][rows[0]["mode"]]==[80555,32446] and
            p40["noise"]["angular_sigma_arcsec"]==evidence["p40"]["angle_sigma_arcsec"],"Fixed profile")
    for g in layout["tripods"]:
        mount=rows[0]["mount_override"]
        require((g["model"],g["tribrach"],g["spreader"])==
                (mount["tripod"],mount["tribrach"],mount["star"]),"GST support")
    cam,lidar,imu=read("rebuild/mobile_config.json")["sensors"]
    for field in ("resolution","fov_deg"):
        require(cam[field]==rows[1][field],"Stereo geometry")
    require(cam["range_m"]==rows[1]["range_gate_m"] and rows[1]["model"]=="RealSense D435f"
            and [cam[k] for k in ("sigma_floor_m","sigma_ratio","dropout")]==[.003,.02,.03],"Depth gate/noise")
    if (root/"rebuild/depth-envelope-v1.json").is_file():
        depth=read("rebuild/depth-envelope-v1.json")
        require(depth["noise_model"]=="d435f-envelope-v1" and depth["variant"]=="D435f"
                and depth["model"]==rows[1]["model"] and depth["resolution"]==rows[1]["resolution"]
                and depth["fov_deg"]==rows[1]["fov_deg"] and depth["range_m"]==[.28,3.]
                and depth["sigma_floor_m"] is None and depth["dropout"]==.009397
                and depth["uncertainty"]["disparity_sigma_px"]==.14,"Envelope overlay")
    require(lidar["range_m"]==rows[2]["range_gate_m"] and lidar["simulated_fov_deg"]==rows[2]["fov_deg"]
            and lidar["navigation_fov_deg"]==rows[2]["navigation_deg"] and
            1+lidar["simulated_fov_deg"]/lidar["angular_resolution_deg"]==rows[2]["directions"]
            and (lidar["sigma_floor_m"],lidar["dropout"])==(.03,.02),"Lidar gate/noise")
    require(rows[3]["measurements_enabled"] is False and "no data used" in imu["role"],"IMU must be disabled")
    require(not offer["hardware_validated"] and not offer["derived_controls"]["verified_hardware_limits"],
            "Unexpected commissioning claim")

    sources={r["filename"]:r for r in read("rebuild/mobile_assets/sources.json")}
    files={r["url"].split("/")[-1]:r for r in evidence["sources"].values() if r["url"].endswith(".xacro")}
    require(set(files)==set(XACRO),"Xacro annex")
    for name in (*XACRO,"robotnik_description-LICENSE.txt","robotnik_sensors-LICENSE.txt"):
        record=sources[name]
        require(digest("rebuild/mobile_assets/"+name)==record["sha256"],"Asset digest "+name)
        if name in files:
            require(files[name]["sha256"]==record["sha256"] and files[name]["url"]==record["url"],
                    "Vendor source mismatch "+name)
    require("MIT License" in local("vendor/three/LICENSE").read_text(encoding="utf8"),"Three.js license")
    line_items=ledger["lines"]
    require(ledger["revision"]==2 and len(line_items)==len({r["id"] for r in line_items})==13
            and all(r["quantity"]*r["unit_usd"]==r["extended_usd"] for r in line_items)
            and sum(r["extended_usd"] for r in line_items)==ledger["scenario_total_usd"]==580784.25
            and ledger["installed_total_usd"] is None,"Equipment estimate")
    require(digest(BOM)=="87a0ddb02e6eaedf27b86b18611bcff783ac6ee6631f509c070b481e3b0275b4"
            and local(BOM).stat().st_size<=10_000_000,"Unreviewed or oversized BOM")
    require(digest(ANNEX+"/cost-ledger-v2.json")=="8c49dfb02797070cf4ff758f0832acb00272488d587a8b75cdaeeB6547fc1108".lower(),
            "Ledger no longer matches the reviewed PDF")
    guide=local("rebuild/portable/HARDWARE.md")
    for link in re.findall(r"\]\(([^)]+)\)",guide.read_text(encoding="utf8")):
        require(not urlsplit(link).scheme,"Use local links in the annex")
        local(str(guide.parent/link))
    return dict(hardware_pointers=len(references),vendor_xacros=len(files),licenses=3,
                sensor_count=offer["sensor_total"],bom_revision=2,estimate_usd=ledger["scenario_total_usd"],
                physical_acceptance=False)


if __name__=="__main__":
    print(json.dumps(check(),indent=2))

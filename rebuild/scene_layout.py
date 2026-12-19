"""Physics and display configuration only. No scene transform is exported to registration."""
import json
import os
from pathlib import Path
import re
import math
from . import hardware

ROOT = Path(__file__).resolve().parents[1]/"research"/"industrial"


def name():
    return os.environ.get("GRAYMATTER_LAYOUT","raised-nine")


def stations(layout=None):
    selected=layout or name()
    if selected=="raised-nine":
        return hardware.stations()
    if not re.fullmatch(r"trial-[a-z0-9-]+",selected):
        raise ValueError("Unexpected physical layout identifier")
    data=json.loads((ROOT/(selected+".json")).read_text(encoding="utf-8-sig"))
    heads=data["stations"]
    ids=[s["id"] for s in heads]
    if selected=="trial-p40-gst-r08":
        from .p40_trial import R08_IDS
        if tuple(ids)!=R08_IDS or data["reserved_mobile_sensor_count"]!=5:
            raise ValueError("Invalid Release 08 station or perception inventory")
    if not ids or len(set(ids))!=len(ids) or 10 in ids or not all(1<=i<=20 for i in ids):
        raise ValueError("Unexpected or duplicate sensor ID")
    if len(ids)+4>20:
        raise ValueError("Reserve four perception devices for the rover")
    for head in heads:
        if len(head["xyz"])!=3 or not all(math.isfinite(x) for x in head["xyz"]) or type(head["inverted"])!=bool:
            raise ValueError("Invalid physical head transform")
    return heads


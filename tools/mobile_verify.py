"""Check the local preview geometry. Run with .venv-analysis Python and no -O.

No object, environment, sensor returns or simulator transforms are inputs.
The optional clearance envelope is a design check only, never a sensor model.
"""
import hashlib
from itertools import product
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1] / "public/mobile"
N = 500
pose = json.loads((ROOT / "poses.json").read_text())
parts = json.loads((ROOT / "parts.json").read_text())
for asset in json.loads((ROOT / "assets.json").read_text()):
    assert hashlib.sha256((ROOT / asset["filename"]).read_bytes()).hexdigest() == asset["sha256"]

arm = ET.parse(ROOT / "mycobot_280_pi.urdf")
joints = arm.findall("joint[@type='revolute']")
assert len(joints) == 6
for joint, part in zip(joints, parts["arm"][2:]):
    assert joint.find("child").get("link") == part["name"]
    for key in ("xyz", "rpy"):
        assert list(map(float, joint.find("origin").get(key).split())) == part[key]
    assert list(map(float, joint.find("axis").get("xyz").split())) == [0,0,1]
    assert [float(joint.find("limit").get(k)) for k in ("lower","upper")] == part["limits"]

start, end = np.array([pose["stow"], pose["inspect"]])
limits = np.array([p["limits"] for p in parts["arm"][2:]])
# Also intersect the two vendor tables, which differ on some joints.
lo = np.maximum(limits[:,0], np.deg2rad([-165,-140,-150,-150,-155,-175]))
hi = np.minimum(limits[:,1], np.deg2rad([165,140,150,150,160,175]))
margin = np.minimum(np.minimum(start,end)-lo, hi-np.maximum(start,end))
assert margin.min() > 0
print("Joint margins in degrees", np.rad2deg(margin).round(4))

hulls = []
with (ROOT / "parts.bin").open("rb") as f:
    for part in parts["base"] + parts["arm"]:
        v = np.fromfile(f, "<f4", 3*part["vertices"]).reshape(-1,3).astype(float)
        t = np.fromfile(f, "<u4", part["indices"])
        assert len(t) == part["indices"] and t.max() < len(v) and np.isfinite(v).all()
        if part["name"] == "base_link":
            # Fit center of the four forward openings on the upper deck.
            corners = []
            for x,y in product((.072,.116),(.018,-.026)):
                a = v[(abs(v[:,0]-x)<.005)&(abs(v[:,1]-y)<.005)&(v[:,2]>.129)]
                corners.append(a.mean(axis=0))
            assert np.allclose(np.mean(corners,axis=0)[:2],pose["mount"][:2],atol=1e-6)
            print("Deck opening centers (mm)", np.round(np.array(corners)*1000,3))
        hulls.append(v[ConvexHull(v).vertices])
    assert f.read(1) == b""

base = np.vstack(hulls[:2])
print("AGV extents (mm)", np.ptp(base,axis=0)*1000)
assert abs(base[:,2].min()) < .00001
print("G_base underside (m)", pose["mount"][2] + hulls[2][:,2].min())

# Gemini 215 nominal envelope. Assume centered mounting 10 mm beyond flange
# origin, width on local X, height on Y and depth on Z. No bracket or cable.
hulls.append(np.array(list(product([-.060,.060],[-.013,.013],[.010,.040]))))


def fk(q):
    r = np.eye(3)
    p = np.array(pose["mount"])
    frames = [(r,np.zeros(3))]*2 + [(r,p)]*2
    for part, angle in zip(parts["arm"][2:],q):
        p = p + r @ part["xyz"]
        r = (r @ Rotation.from_euler("xyz",part["rpy"]).as_matrix()
             @ Rotation.from_euler("z",angle).as_matrix())
        frames.append((r,p))
    return frames + [frames[-1]]


def gap(a,b,ra,rb):
    # Each positive projection gap is a conservative lower bound on distance.
    g = np.maximum(a.min(0)-b.max(0), b.min(0)-a.max(0)).max()
    if g > .010:
        return g
    axis = b.mean(0)-a.mean(0)
    axes = np.column_stack((ra,rb,axis/np.linalg.norm(axis)))
    x,y = a@axes, b@axes
    return max(g,np.maximum(x.min(0)-y.max(0),y.min(0)-x.max(0)).max())


# Upper bound in m per unit interpolation fraction for any point on a link.
# Each joint contributes |delta angle| times a bound on its lever arm.
lengths = np.array([np.linalg.norm(p["xyz"]) for p in parts["arm"][2:]])
speeds = [0.]*4
for k,h in enumerate(hulls[4:]):
    last = min(k,5)
    radius = np.linalg.norm(h,axis=1).max()
    speeds.append(sum(abs(end[j]-start[j])*(radius+lengths[j+1:last+1].sum())
                      for j in range(last+1)))

best = np.inf
lows, highs = [], []
for step,q in enumerate(np.linspace(start,end,N+1)):
    frames = fk(q)
    vs = [h@r.T+p for h,(r,p) in zip(hulls,frames)]
    if step in (0,N):
        r,p = frames[-1]
        J = np.stack([np.r_[np.cross(a[:,2],p-b),a[:,2]] for a,b in frames[4:10]],axis=1)
        assert np.linalg.matrix_rank(J) == 6
        print("Stow" if step == 0 else "Inspect", "flange xyz",p,"local Z",r[:,2])
        print("Envelope bounds",vs[-1].min(0),vs[-1].max(0))
        if step == 0:
            cloud = np.vstack(vs[2:])
            assert np.all(cloud.min(0)[:2]>=base.min(0)[:2])
            assert np.all(cloud.max(0)[:2]<=base.max(0)[:2])
            print("Stowed height",cloud[:,2].max())
        else:
            assert np.linalg.norm(r[:,2]-[1,0,0]) < 2e-5
    # Exclude mating neighbors in the arm chain only. Test both AGV pieces
    # against every arm part, and check flange to envelope separately.
    for i,a in enumerate(vs):
        lows.append(a.min(0)-speeds[i]/(2*N))
        highs.append(a.max(0)+speeds[i]/(2*N))
        if i>=2:
            best = min(best,a[:,2].min()-speeds[i]/(2*N))
        for j in range(max(2,i+1),len(vs)):
            if i>=2 and j == i+1 and j!=10:
                continue
            # Every time lies within 1/(2N) of a sample. Subtract possible
            # motion of both bodies to cover the interval between samples.
            bound = gap(a,vs[j],frames[i][0],frames[j][0])-(speeds[i]+speeds[j])/(2*N)
            assert bound > 0, (step,i,j,bound)
            best = min(best,bound)
print("Conservative swept bounds (m)",np.min(lows,0),np.max(highs,0))
print("Lower bound on separation for tested pairs (mm)", best*1000)

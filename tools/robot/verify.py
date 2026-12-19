"""Check world-space positions against the Burger URDF and sensor metadata."""
from pathlib import Path
import json
import struct

public = Path(__file__).resolve().parents[2] / "public/robot"
glb = (public / "robot.glb").read_bytes()
magic, version, length, n, kind = struct.unpack_from("<4sIII4s", glb)
assert (magic, version, length, kind) == (b"glTF", 2, len(glb), b"JSON")
doc = json.loads(glb[20:20+n])
data = memoryview(glb)[28+n:]
assert doc["buffers"] == [{"byteLength":len(data)}]
assert not doc.get("images")
assert doc["scenes"][doc["scene"]]["nodes"] == list(range(4))
sensor = json.loads((public / "sensor.json").read_text())
assert sensor["origin"] == [0, 0, 0.182]
expected = {"base_link":[0,0,0.01], "wheel_left_link":[0.032,0.08,0.033],
            "wheel_right_link":[0.032,-0.08,0.033], "base_scan":sensor["origin"]}
for node in doc["nodes"]:
    name = node["name"]
    offset = node["translation"]
    assert offset == expected.pop(name)
    assert not {"scale","rotation","matrix","children"}.intersection(node)
    points = []
    for prim in doc["meshes"][node["mesh"]]["primitives"]:
        a = doc["accessors"][prim["attributes"]["POSITION"]]
        assert a["componentType"] == 5126 and a["type"] == "VEC3"
        v = doc["bufferViews"][a["bufferView"]]
        start = v["byteOffset"]
        points.extend(struct.iter_unpack("<3f", data[start:start+v["byteLength"]]))
    bounds = [(min(axis)+d, max(axis)+d) for axis,d in zip(zip(*points),offset)]
    print(name, [(round(a,8),round(b,8)) for a,b in bounds])
    if name == "base_scan":
        assert bounds[2][0] < offset[2] < bounds[2][1]
        assert abs(bounds[2][1] - 0.191) < 1e-8
    else:
        assert abs(bounds[2][0]) < 1e-8
    if name == "base_link":
        assert all(abs(a+b) < 1e-8 for a,b in bounds[:2])
assert not expected
print("Verified dimensions, ground plane, scan origin and embedded data.")

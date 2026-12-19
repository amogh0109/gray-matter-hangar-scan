"""Build the pinned TurtleBot3 Burger model using only Python 3.11+."""
from collections import defaultdict
from hashlib import sha256
import json
from math import cos, sin, pi, hypot
from pathlib import Path
import shutil
import struct
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
SOURCE = HERE / "source"
PACKAGE = SOURCE / "turtlebot3_description"
PUBLIC = HERE.parents[1] / "public/robot"
SENSOR = "ROBOTIS LDS-01"

# sRGB, metallic, roughness. Original STLs have no colors.
FINISH = {
    "Deck": ("555f69", 0.15, 0.55),
    "Rubber": ("21262b", 0, 0.88),
    "Graphite": ("303942", 0.12, 0.46),
    "Alloy": ("bdc8d2", 0.60, 0.32),
    "PCB": ("126859", 0.12, 0.52),
    "Amber": ("ff761f", 0.13, 0.35),
    "Blue": ("255791", 0.10, 0.55),
}


def components(path):
    """Separate solid parts by vertex connectivity, in stable size order."""
    parents = {}

    def root(a):
        while parents[a] != a:
            parents[a] = parents[parents[a]]
            a = parents[a]
        return a

    tris = []
    for t in struct.iter_unpack("<12fH", path.read_bytes()[84:]):
        a, b, c = t[3:6], t[6:9], t[9:12]
        for p in a, b, c:
            parents.setdefault(p, p)
        parents[root(b)] = root(a)
        parents[root(c)] = root(a)
        tris.append((a, b, c))
    groups = defaultdict(list)
    for tri in tris:
        groups[root(tri[0])].append(tri)
    return sorted(groups.values(), key=len, reverse=True)


def caster():
    # The STL represents the ball as a zero-thickness diamond. Reconstruct its
    # 9.525 mm sphere and raise it 0.1225 mm to meet the wheel contact plane.
    def pt(i, j):
        a, b = pi * i / 12, pi * j / 12
        r = 4.7625
        return (-49 + r*sin(a)*cos(b), r*sin(a)*sin(b), r*(1+cos(a)) - 10)
    for i in range(12):
        for j in range(24):
            a, b, c, d = pt(i,j), pt(i+1,j), pt(i+1,j+1), pt(i,j+1)
            if i < 11:
                yield a,b,c
            if i > 0:
                yield a,c,d


def finish(name, part, tri):
    if name.startswith("wheel"):
        return "Rubber" if part == 0 else "Alloy"
    if name == "base_scan":
        if part:
            return "Alloy"
        # Highlight the top of the optical housing.
        return "Amber" if min(p[2] for p in tri) >= 4.8 else "Graphite"
    if part < 4:
        return "Deck"
    if part in (43, 47):
        return "PCB"
    if part == 140:
        return "Blue"
    if part in (4, 5, 9, 11, 12, 13, 14, 15, 16, 141) or 19 <= part <= 30:
        return "Graphite"
    return "Alloy"


def material(name):
    hexcode, metal, rough = FINISH[name]
    rgb = [((x/255 + 0.055)/1.055)**2.4 for x in bytes.fromhex(hexcode)]
    return {"name": name, "pbrMetallicRoughness": {
        "baseColorFactor": rgb + [1], "metallicFactor": metal, "roughnessFactor": rough}}


def geometry(tris):
    # Keep sharp CAD edges while sharing vertices within smooth patches.
    vertices, normals, indices = [], [], []
    groups = defaultdict(list)
    for a, b, c in tris:
        x,y,z = (v-u for u,v in zip(a,b))
        i,j,k = (v-u for u,v in zip(a,c))
        cross = (y*k-z*j, z*i-x*k, x*j-y*i)
        length = hypot(*cross)
        if length < 1e-15:
            continue
        normal = tuple(v/length for v in cross)
        for p in (a,b,c):
            for idx, ref in groups[p]:
                if sum(v*w for v,w in zip(ref,normal)) > 0.85:
                    normals[idx] = tuple(v+w for v,w in zip(normals[idx],normal))
                    break
            else:
                idx = len(vertices)
                groups[p].append((idx, normal))
                vertices.append(p)
                normals.append(normal)
            indices.append(idx)
    unit = [tuple(v/hypot(*n) for v in n) for n in normals]
    return vertices, unit, indices


def build():
    for line in (HERE / "SHA256SUMS").read_text().splitlines():
        digest, path = line.split("  ")
        if sha256((SOURCE/path).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Unexpected source file {path}")
    urdf = ET.fromstring((PACKAGE/"urdf/turtlebot3_burger.urdf").read_text()
                         .replace("${namespace}", ""))
    joints = {j.find("child").get("link"): j for j in urdf.findall("joint")}

    def coords(element, key="xyz"):
        return tuple(map(float, element.get(key).split()))

    def offset(link):
        if link == "base_footprint":
            return (0,0,0)
        j = joints[link]
        parent = offset(j.find("parent").get("link"))
        return tuple(a+b for a,b in zip(parent, coords(j.find("origin"))))

    center = coords(urdf.find("link[@name='base_link']/visual/origin"))
    data = bytearray()
    gltf = {"asset": {"version":"2.0", "generator":"TurtleBot3 Burger conversion",
                      "copyright":"ROBOTIS TurtleBot3 contributors, Apache-2.0. Modified for Z-up rendering."},
            "scene":0, "scenes":[{"nodes":[]}], "nodes":[], "meshes":[],
            "materials":[material(m) for m in FINISH], "accessors":[], "bufferViews":[]}

    def accessor(values, kind):
        index = kind == "indices"
        view = {"buffer":0, "byteOffset":len(data), "target":34963 if index else 34962}
        item = {"bufferView":len(gltf["bufferViews"]), "type":"SCALAR" if index else "VEC3",
                "count":len(values), "componentType":5126}
        if index:
            short = max(values) < 65535
            item["componentType"] = 5123 if short else 5125
            data.extend(struct.pack(f"<{len(values)}{'H' if short else 'I'}", *values))
        else:
            for v in values:
                data.extend(struct.pack("<3f", *v))
            if kind == "POSITION":
                item.update(min=list(map(min,zip(*values))), max=list(map(max,zip(*values))))
        view["byteLength"] = len(data) - view["byteOffset"]
        data.extend(bytes(-len(data)%4))
        gltf["bufferViews"].append(view)
        gltf["accessors"].append(item)
        return len(gltf["accessors"])-1

    for link in urdf.findall("link[visual]"):
        name = link.get("name")
        visual = link.find("visual/origin")
        # The only nonzero RPYs are equal and opposite wheel rotations about X.
        assert all(a+b == 0 for a,b in zip(coords(visual,"rpy"),
                                            coords(joints[name].find("origin"),"rpy")))
        xyz = [round(a+b-c, 9) for a,b,c in zip(offset(name),coords(visual),center)]
        if name == "base_scan":
            sensor = {"origin":xyz, "model":SENSOR, "robot":"TurtleBot3 Burger"}
        mesh = link.find("visual/geometry/mesh")
        scale = coords(mesh,"scale")
        path = SOURCE / mesh.get("filename").removeprefix("package://")
        batches = defaultdict(list)
        for part, tris in enumerate(components(path)):
            if name == "base_link" and part == 261:
                tris = caster()
            for tri in tris:
                batch = batches[finish(name,part,tri)]
                # Snap the 19 nm wheel tessellation gap to the ground.
                batch.append(tuple((x*scale[0], y*scale[1], -xyz[2] if
                                   abs(z*scale[2]+xyz[2]) < 1e-7 else z*scale[2]) for x,y,z in tri))
        prims = []
        for key, tris in batches.items():
            pos, norms, indices = geometry(tris)
            prims.append({"material":list(FINISH).index(key),
                          "attributes":{"POSITION":accessor(pos,"POSITION"),
                                        "NORMAL":accessor(norms,"NORMAL")},
                          "indices":accessor(indices,"indices")})
        gltf["scenes"][0]["nodes"].append(len(gltf["nodes"]))
        gltf["nodes"].append({"name":name, "mesh":len(gltf["meshes"]), "translation":xyz})
        gltf["meshes"].append({"name":name, "primitives":prims})
        print(name, xyz, sum(map(len,batches.values())), "source triangles")

    gltf["buffers"] = [{"byteLength":len(data)}]
    header = json.dumps(gltf,separators=(",",":")).encode()
    header += b" " * (-len(header)%4)
    blob = (struct.pack("<4sIIII", b"glTF", 2, 28+len(header)+len(data), len(header), 0x4e4f534a)
            + header + struct.pack("<I4s", len(data), b"BIN\0") + data)
    PUBLIC.mkdir(exist_ok=True, parents=True)
    (PUBLIC/"robot.glb").write_bytes(blob)
    (PUBLIC/"sensor.json").write_text(json.dumps(sensor,separators=(",",":"))+"\n")
    shutil.copyfile(SOURCE/"LICENSE", PUBLIC/"LICENSE.txt")
    print(len(blob), "bytes", sha256(blob).hexdigest())


if __name__ == "__main__":
    build()

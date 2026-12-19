"""Fixed FARO array. Nominal simulation geometry belongs on the physics side only."""
from pathlib import Path
import json

CONFIG = Path(__file__).with_name("sensors.json")
_LAYOUT = (
    (39.2, 0., 1.178), (0., -35.2, 1.178), (-39.2, 0., 1.178), (0., 35.2, 1.178),
    (39.2, -22., 14.178), (-39.2, -22., 14.178),
    (-39.2, 22., 14.178), (39.2, 22., 14.178), (0., 0., 30.),
)


def stations():
    """Optical centers in metres, Z-up. S09 rotates 180 degrees about X."""
    return [dict(id=i, xyz=list(p), inverted=i == 9)
            for i, p in enumerate(_LAYOUT, 1)]


def sensor_config():
    """Return fresh public specs with no station poses."""
    return json.loads(CONFIG.read_text(encoding="utf-8"))


def head_meshes():
    """Display data as (part, RGB 0..255, float32 triangles [n,3,3] in metres)."""
    from .fixed_mesh import head_meshes as load
    return load()


def mjcf_parts(placements=None, *, group=3, contype=1, conaffinity=1):
    """Return (asset children XML, worldbody children XML, virtual STL dict).

    Use stations() dicts or engine_scene.rig() triples on the scene side only.
    Exclude this group for self rays
    or use MuJoCo bodyexclude for each emitter to retain other heads as blockers.
    The shell uses its MuJoCo convex hull for conservative contact detection.
    """
    import numpy as np
    from .fixed_mesh import binary_stl

    meshes = head_meshes()
    definitions, bodies, files = [], [], {}
    # Flat display glass cannot form a MuJoCo convex mesh by itself.
    for part,rgb,tri in meshes:
        if part == 'screen':
            continue
        key = 'focus_'+part
        if part == 'shell':
            tri = np.concatenate([tri, next(t for p,_,t in meshes if p=='screen')])
        files[key+'.stl'] = binary_stl(tri)
        definitions.append(f'<mesh name="{key}" file="{key}.stl" inertia="shell"/>')
    for s in stations() if placements is None else placements:
        if isinstance(s,dict):
            sid, position = s['id'], s['xyz']
            quat = '0 1 0 0' if s['inverted'] else '1 0 0 0'
        else:
            from scipy.spatial.transform import Rotation
            sid, position, orientation = s
            quat = ' '.join(map(str, Rotation.from_matrix(orientation).as_quat(scalar_first=True)))
        name = 'S%02d' % sid
        xyz = ' '.join(map(str,position))
        bodies.append(f'<body name="{name}" pos="{xyz}" quat="{quat}">')
        for part,rgb,_ in meshes:
            if part == 'screen':
                continue
            color = ' '.join(f'{v/255:.5f}' for v in rgb)
            bodies.append(f'<geom name="{name}_{part}" type="mesh" mesh="focus_{part}" '
                          f'rgba="{color} 1" group="{group}" contype="{contype}" '
                          f'conaffinity="{conaffinity}" density="0"/>')
        bodies.append('</body>')
    return ''.join(definitions), ''.join(bodies), files


def add_scanners(root, placements=None, **kwargs):
    """Append scanner geometry to an ElementTree mujoco root. Return virtual files."""
    import xml.etree.ElementTree as ET
    meshes, bodies, files = mjcf_parts(placements, **kwargs)
    for tag, children in [('asset',meshes),('worldbody',bodies)]:
        section = root.find(tag)
        if section is None:
            section = ET.SubElement(root,tag)
        section.extend(ET.fromstring(f'<parts>{children}</parts>'))
    return files


def fov_segments(inverted=False, radius=1., steps=48):
    """Local relative endpoints [N,2,3] for a scanner centered on the origin.

    These are display guides, never sensor observations. Apply the estimated
    rotation yourself with inverted=False when displaying registered data.
    """
    import numpy as np
    if radius <= 0 or steps < 4:
        raise ValueError('Positive radius and at least four steps required')
    az = np.linspace(0,2*np.pi,steps+1)
    el = np.linspace(-np.pi/3,np.pi/2,steps+1)
    def points(a,e):
        return radius*np.array(np.broadcast_arrays(np.cos(a)*np.cos(e),
                                                   np.sin(a)*np.cos(e),np.sin(e))).T
    curves = [points(az,-np.pi/3),points(az,0.)]
    for a in np.arange(8)*np.pi/4:
        curves.append(np.vstack((np.zeros(3),points(a,el))))
    pairs = np.concatenate([np.stack([c[:-1],c[1:]],axis=1) for c in curves])
    return pairs * ([1,-1,-1] if inverted else [1,1,1])


def station_subset(mode="nine"):
    """Geometry comparisons only. No subset has certified physical supports."""
    count = {"nine":9, "upright":8, "floor":4}[mode]
    return stations()[:count]


def acquisition_budget(profile, *, count=9, scan_s=None, idle_s=0., initial_wh=None):
    """SI units. One parallel sweep. Never credit preview stride as a time saving.

    Without a supplied duration this is a lower bound only. Do not pass the
    lower bound off as the actual acquisition time or battery remaining.
    """
    from math import isfinite
    config = sensor_config()
    power = config['power']
    if not isinstance(count, int) or not 1 <= count <= 9:
        raise ValueError('Expected 1 to 9 fixed heads')
    columns, rows = config['profiles'][profile]
    bound = max(columns*rows/config['max_points_s'], columns/(2*config['max_vertical_hz']))
    dt = bound if scan_s is None else scan_s
    wh = power['capacity_wh'] if initial_wh is None else initial_wh
    if (not all(map(isfinite,(dt, idle_s, wh))) or dt < bound or idle_s < 0
            or not 0 <= wh <= power['capacity_wh']):
        raise ValueError('Impossible sweep duration or energy state')
    need = (power['scan_w']*dt+power['idle_w']*idle_s)/3600
    exhausted = need > wh or dt+idle_s > power['typical_runtime_s']
    return dict(profile=profile, count=count, duration_s=scan_s,
                sweep_lower_bound_s=bound, parallel_scan_w=count*power['scan_w'],
                required_wh_per_head=need,
                remaining_wh_per_head=None if exhausted or scan_s is None else wh-need,
                exhaustion=exhausted,
                status='stop' if exhausted else 'lower bound only' if scan_s is None else 'nominal estimate',
                unattended_recharge=False)

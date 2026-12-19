"""Release 08 manufacturer's OA111 and MR130 CAD in UR tool0. See hardware.md."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ASSETS = Path(__file__).resolve().parent/'r08_wrist'
# ISO50 flange seating plane is native OA111 Z=0. Select 180 degree indexing,
# strain relief on tool -Y. The +Y orientation conflicted with wrist 1 in stow.
# MR130 two front holes at (-50/0,0,50), third at (-25,0,1) mm.
# OA111 holes at (+/-25,65,50.5), third at (0,65,1.5) mm.
INDEX = np.diag([-1.,-1.,1.])
CAM_SEAT = INDEX @ np.array([.025,.065,.0005])
TOOL_T_OPTICAL = np.eye(4)
TOOL_T_OPTICAL[:3,:3] = INDEX @ np.diag([-1.,-1.,1.])
TOOL_T_OPTICAL[:3,3] = CAM_SEAT + INDEX @ [.031,.0295,.040]
TOOL_T_OPTICAL.flags.writeable = False
MASS_KG = {'oa111':.17, 'mr130':1.0}


def _vec(v):
    return ' '.join(format(float(x),'.12g') for x in v)


def attach(root, tool_body):
    """MuJoCo XML attachment. No fictitious cable route or sensing at the flange."""
    if tool_body.get('name')!='r08_tool0' or root.find('.//site[@name="mr130_optical"]') is not None:
        raise ValueError('Expected bare UR12e r08_tool0')
    asset = root.find('asset')
    if asset is None:
        asset=ET.SubElement(root,'asset')
    for part,xyz,color in [('oa111',[0,0,0],'.40 .42 .44 1'),
                           ('mr130',CAM_SEAT,'.15 .17 .19 1')]:
        key='r08_'+part
        ET.SubElement(asset,'mesh',name=key,file=(ASSETS/(part+'.stl')).as_posix(),
                      scale='.001 .001 .001',inertia='shell')
        ET.SubElement(tool_body,'geom',name=key,type='mesh',mesh=key,group='3',
                      pos=_vec(xyz),quat='0 0 0 1',mass=str(MASS_KG[part]),rgba=color,
                      contype='8',conaffinity='11')
    return ET.SubElement(tool_body,'site',name='mr130_optical',
                         pos=_vec(TOOL_T_OPTICAL[:3,3]),quat='1 0 0 0',
                         size='.0001',rgba='0 0 0 0')

"""Profiles for the physical rover. No variant selection by object or score."""
from functools import lru_cache

import numpy as np
from scipy.spatial import Delaunay
import trimesh

REFERENCE = 'rbkairos-reference-d435'
SAFETY = 'rbkairos-safety-d435f'
SOURCE = ('https://raw.githubusercontent.com/RobotnikAutomation/robotnik_simulation/'
          '8273bc97470c6c4ec532b4223f0af0e0ab18e644/robotnik_gazebo_ignition/'
          'config/profile/rbkairos/rbkairos_ros2_control.yaml')
SHEET = ('https://www.realsenseai.com/wp-content/uploads/2026/03/'
         'RealSense-D400-Series-Datasheet-Mar-2026.pdf')
WHEEL_ACCEL = 10.


@lru_cache(maxsize=1)
def filter_mesh():
    """D435f Fig 10-10 NIR layer in metres, referenced to the floor.

    The 0.5 mm product-table thickness bounds the 0.30 +/- 0.05 mm
    component drawing. Keep the vendor Xacro's visual front and optical
    frame separately. Neither is a calibrated installation transform.
    """
    def stadium(center, width, height):
        a = np.linspace(-np.pi/2,np.pi/2,25)
        half = np.column_stack([height/2*np.cos(a)+(width-height)/2,
                                height/2*np.sin(a)])
        return np.vstack([half,-half])+[center,0.]

    outer = stadium(80.99/2,80.99,15.99)
    projector = stadium(29.,19.08,12.91)
    angle = np.linspace(0.,2*np.pi,48,endpoint=False)
    rgb = np.column_stack([73.+4*np.cos(angle),4*np.sin(angle)])
    points = np.vstack([outer,projector,rgb])
    faces = Delaunay(points).simplices
    keep = np.ones(len(faces),bool)
    for opening in (projector,rgb):
        keep &= Delaunay(opening).find_simplex(points[faces].mean(1)) < 0
    solid = trimesh.creation.extrude_triangulation(points,faces[keep],height=.5)
    if not solid.is_volume or solid.euler_number != -2:
        raise ValueError('Filter requires two clear apertures')
    v = solid.vertices[:,[2,0,1]]*.001+[.3834,-.038,.37762]
    return v, solid.faces


def describe(key):
    if key not in (REFERENCE, SAFETY):
        raise ValueError('Unknown mobile_profile')
    result = dict(profile=key, camera='D435f' if key==SAFETY else 'D435',
                  optical_floor_m=[.3685,.020,.37762], calibrated=False,
                  wheel_radius_m=.127, wheel_geometry='Robotnik Xacro 48b4d3c',
                  wheel_acceleration_reference_rad_s2=WHEEL_ACCEL,
                  controller_source=SOURCE, hardware_limits_verified=False,
                  limits_note='Simulation comparison only. ROS 2 radius 0.11 differs from 0.127 m Xacro.')
    if key == SAFETY:
        v,f = filter_mesh()
        result.update(offer='404396-2075',camera_article='82635D435FDK',
                      sheet=SHEET+'#page=140',depth_origin_behind_cover_m=.0047,
                      filter_mesh=dict(name='mobile_rgbd_nir',vertices=v.round(10).tolist(),
                                       faces=f.tolist(),frame='base footprint, Z up, metres'),
                      filter_reference='CLAREX NIR-75N. Product table 0.5 mm, Fig 10-10 acrylic 0.30 +/- 0.05 mm.',
                      mechanical_gap='Xacro case front 14.9 mm ahead of optical origin. Housing/chassis overlap. Verify assembly.',
                      wheel_limit='Controller-profile acceleration used as an additional simulated torque cap.')
    return result

# TurtleBot3 Burger asset

Run from the project root with Python 3.11 or newer. No external libraries or network are needed.

```sh
python tools/robot/convert.py
python tools/robot/verify.py
```

The converter checks SHA256SUMS before building. The unmodified files in source/ are from [ROBOTIS turtlebot3, humble revision 68c1092](https://github.com/ROBOTIS-GIT/turtlebot3/tree/68c10923b42b144d13abaeab4090ad7590cdcf9c). Each relative path in SHA256SUMS identifies its upstream file below that revision.

The [package manifest](source/turtlebot3_description/package.xml) identifies the model authors and Apache 2.0 license. Distribute public/robot/LICENSE.txt and ATTRIBUTION.txt with robot.glb.

## Coordinates

The raw node transforms use ROS conventions in metres, +X forward, +Y left and +Z up. Consumers that assume the glTF Y-up convention need to account for this. The ground origin sits at the center of the chassis. Compared with the URDF base_footprint, X increases by 0.032 m for every node. Both wheels have pivots on the axle at x = 0.032 m and rotate about Y. Their visual and joint roll angles cancel. The scan joint sits 0.172 m above the 0.010 m base_link frame. The resulting base_scan origin is [0, 0, 0.182] m.

The upstream file names the sensor lds.stl. Its dimensions and Burger mounting match the [ROBOTIS LDS-01](https://emanual.robotis.com/docs/en/platform/turtlebot3/appendix_lds_01/). The complete sensor is a single stationary assembly in the URDF. Animate scan rays independently of its housing. The GLB includes no animation tracks.

## Conversion and verification

The script assigns display colors by connected STL component, uses indexed geometry with crease-aware normals and keeps the four visual meshes as separate nodes. It reconstructs the collapsed rear ball using its original diameter, moving it up 0.1225 mm to touch the ground. The tire bottoms are snapped to the same plane within 0.00002 mm.

The verifier reads the binary positions and node transforms. The generated file also passed Khronos glTF Validator 2.0.0-dev.3.10 with zero errors and warnings.

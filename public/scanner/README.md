# Vertical profiler for the TurtleBot3 Burger

Original procedural visual model of the Hokuyo UTM-30LX-EW and a proposed mounting assembly. The generated mesh and source scripts are MIT licensed under LICENSE.txt. No vendor CAD, photographs, textures, fonts or robot meshes are embedded. Product names identify the equipment depicted. Trademarks remain with their respective owners. This is an independent visualization without manufacturer endorsement.

## Integration

Load scanner.glb directly as a child of the robot ground frame, at [0, 0, 0.302] m with identity rotation and unit scale. The file uses the same right-handed Z-up coordinates as robot.glb. This project convention differs from standard glTF Y-up. Disable any automatic axis conversion when using other importers.

The local origin is the optical center. Robot +X is forward, +Y is left, +Z is up. The window faces the sky and the cap faces forward. A ray has direction [0, cos(theta), sin(theta)] with theta sweeping from +Y through +Z to -Y. The hardware sector spans -45 through 225 degrees. The simulator crops this to -2 through 182 degrees. Keep the housing out of scene ray targets. The optical window uses an opaque smoked finish for display.

## Dimensions and assumptions

- The [Hokuyo specifications and reference photo](https://www.hokuyo-aut.jp/search/single.php?serial=170) and [external dimension drawing](https://www.hokuyo-aut.jp/p/plan/utm_30lx_ew_ed_1654503702.png) informed the 62 × 62 × 87.5 mm housing, 56 mm cap, 28 mm optical window, approximately 61 mm optical axis offset from the mounting face, 53 mm square M3 pattern and dual cable exits. The mounting face is at local X = -61 mm. Small details including the molded contours, LED positions, finishes, cable paths and markings are approximations. Fasteners are represented by visible heads. No internal mechanisms or functional threads are modeled.
- The proposed 3 mm aluminum bridge sits at 195–198 mm above ground. Four 43.5 mm posts extend to the model's 151.5 mm deck at X = -40 or +32 mm and Y = ±40 mm. This leaves 4 mm nominal clearance over the 191 mm stock scanner. Consequently the full asset reaches 150.5 mm below the optical center. The bridge underside is 107 mm below it. A gusseted rear plate provides the mounting face and a path for heat dissipation. Cable runs end at the deck.
- [ROBOTIS lists a 15 kg maximum payload](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/) for the Burger. The 210 g sensor without cables plus approximately 197 g of modeled aluminum gives a subtotal of 407 g before cables, fasteners, pads and power electronics. The estimate uses mesh volume and 2.70 g/cm³, ignoring small intersections. The nominal payload leaves ample margin by mass. Deck strength, actual hole locations, dynamic stability, clearances under flex, cable routing and heat rejection still require physical checks. The posts and cables can occlude the stock horizontal LDS. The simulation uses the upper profiler only.
- The [Hokuyo electrical and installation specification](https://hokuyo-usa.com/application/files/1116/8019/8595/UTM-30LX-EW_Specification.pdf) calls for 12 V DC ±10%, up to 1 A, Ethernet and adequate heat dissipation. Verify the power supply, runtime and thermal performance for a physical build. This is a visual design and provides no fabrication tolerances or safety certification.

## Reproduce

After installing the project's dependencies, run these commands from the repository root with Node.js 22 or newer.

    node tools/scanner/build.mjs
    node tools/scanner/verify.mjs

The verifier loads both embedded GLBs with Three.js, checks triangle areas, normals, heights and four deck contacts, and casts 1,081 rays through the optical center at 0.25° spacing to check for obstructions across the complete hardware sector.

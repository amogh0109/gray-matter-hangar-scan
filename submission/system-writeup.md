# System design

## How the system works

1. Fifteen Leica P40 scanners capture the stationary object from different sides. They scan twice, then focus on locations where the measured surface is incomplete. Each scanner is limited by its modeled battery reserve.
2. A Robotnik RB-KAIROS+ rover uses the two modeled SICK S300 scanners and wheel movement to find and approach gaps. The UR12e arm carries the Zivid MR130 camera. The arm folds during travel, and the rover stops before the camera takes each detailed scan.
3. The system estimates scanner positions from noisy measurements and arm encoders, aligns overlapping scans, and keeps only accepted measurements. It combines those points into one downloadable PLY file. Rejected measurements and unexpected contacts are logged.
4. A separate accuracy check compares the finished cloud with a reference surface after scanning. Object reference geometry and simulator-known positions are excluded from scan planning and registration.

## Equipment and operation

18 modeled perception products actively produce measurements: 15 P40s, two S300s and one MR130. The D435 camera and VN-100 IMU are factory or housing references with no demonstrated active measurement stream, reserved within the 20-product maximum. Joint encoders measure robot movement. No additional active perception hardware or object-touching component is selected. The object remains stationary; tripod feet and power-kit seats contact their supports.

The fixed power model uses a lower catalog pack capacity with 188.97 Wh usable per head, 60 W nominal and 95 W stress. Typical catalogue-based external recharge is 3.5 hours. No charging cycle is simulated and the kit internal batteries receive no acquisition energy credit. Actual loaded rover endurance and charge time, camera 24 V / 5 A supply, real cable fit, fixture retention and factory delivered variants require verification. This is a simulated design; physical commissioning and safety certification are open.

## Measured results

The best staged combined scan reached 97.2242% of the object surface within 3 mm and 99.9094% within 100 mm, using one million matched independent surface samples. The combined output contains 1,796,233,454 measured points and a verified 21.55 GB PLY. It combines separately calibrated runs; its final continuation added no accepted points after five attempted exposures and recorded zero motion events.

The earlier fresh run reached 97.1299% within 3 mm and 99.9073% within 100 mm before it was stopped. A successful uninterrupted fresh scan and the project 99.7% target remain outstanding. Hardware price, fit, battery and electrical gaps are shown in this BOM. Current judge site: https://amogh0109.github.io/gray-matter-hangar-scan/best/
## Pricing update

The prior $530,540 known-price amount is supplemented by $53,994 for a supplier guide price of the RB-KAIROS+ base (CHF 42,800 excluding VAT) and $37,453 for the separate UR12e OEM DC reference arm (EUR 31,875 excluding VAT). Both use the same historical ECB 31 December 2025 conversion rates as the original BOM. The resulting $621,987 is a sourced planning subtotal, not an installed system quote. The base and arm are estimated separately once; the eventual integrated offer must replace both figures. The MR130 still requires a manufacturer quote. Its OEM AC adapter has a $176.25 reference price but a rover-compatible DC source and wiring remain unqualified and excluded.

A completed fresh upload, clean independent local run, battery/charging realism, final noise and sensor settings, all-path proof of no object geometry or simulator-known positions entering processing, and full-run collision visualization/logging remain unresolved. These are engineering and verification tasks, not assumed from the available staged score.
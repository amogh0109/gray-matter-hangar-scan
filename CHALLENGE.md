# Hangar Scan Challenge

**How can an autonomous system find one unknown object in a hangar and scan as much of its surface as possible, including gaps, undersides and occluded areas, using realistic commercial hardware?**

Extracted from GrayMatter Robotics’ [Brief](https://gmr-hack-26.vercel.app/), [Environment](https://gmr-hack-26.vercel.app/environment), [FAQ](https://gmr-hack-26.vercel.app/ask-questions#faq) and [submission form](https://gmr-hack-26.vercel.app/submit) on December 16, 2026. The [sample](https://gmr-hack-26.vercel.app/sample-submission) is illustrative.

## TASK AND TEST CONDITIONS
Simulation only; asynchronous 48-hour challenge. Two deliverables: autonomous system design/software pipeline for maximum object-surface scan coverage, and hangar system BOM. Cover all surfaces including small gaps, undersides and regions occluded by hangar structures. Each test has one object, ranging from a small part to a large structure, with unknown identity, position and orientation. System must search and find it, without object-specific human settings.
The simulator receives hangar STL and object STL to build the scene. At test time the pipeline may read the hangar STL only. Object STL is judge ground truth; it must not feed planning, registration, or cloud creation. Every output point must originate in a simulated sensor measurement.
Ten unpublished test objects: five tests via shareable link and five locally via GitHub repository. Top submissions have the simulation rebuilt from the repository. Hangar STL and sample Boeing 787-10 STL are provided for development/testing and may be used as desired during development; this does not permit test-time object geometry leakage or hardcoding object-specific behavior. Output: one stitched object point cloud in one world frame, PLY (.ply).
Sanding/other surface processes are out of scope. Manipulation is for moving sensors; never move or flip the object. Apply FAQ exception for declared planned contact below.

## ENVIRONMENT CONSTRAINTS
STL is the hangar map; no system component may move through its geometry. Feasible camera/structural installations permitted; added supports/fiducials/structures belong in BOM.
Metres; z up; floor z=0; origin at hangar centre; length x, width y.
Clear floor 80 x 72 m; eaves 24 m; ridge 31 m. Shell walls, floor and roof 0.5 m thick; fully closed, no door. Gable ridge along length, rise 7 m (about 11 degrees).
Catwalks around full inner perimeter at deck heights 6 and 12 m; decks 1.5 m wide and 0.15 m thick. Guardrails 1.1 m tall, posts at maximum 1.5 m separation, top rail, midrail, toe board.
Runways: two I-beams along long walls, 0.9 m deep, 0.4 m flanges, undersides z=20 m; wall brackets about every 8 m.
Crane: double girder with two 1.2 m I-beams on end trucks; initial parked x=-12 m, trolley y=6 m, hook block to z=19.5 m.
Reference 787-10: 68.3 m long, 60.1 m span, 17 m tall, at least 1 m clearance; catwalk edges about 4.3 m beyond nose/tail and 4.4 m beyond wingtips; hook 2.5 m above tail. These are environment/sample facts, not universal test object dimensions or poses.
The Environment page describes a watertight hollow hangar with 35,794 triangles and no hidden internal faces. The provided binary STL contains 34,156 triangles. Assume object surfaces are plain and matte.

## SEVENTEEN OFFICIAL RULES

**R1** Real commercially available robots, platforms and sensors; no imaginary hardware.

**R2** Model actual sensor FOV, range, resolution and noise, not idealized versions; actual robot/drone reach, payload, joint limits, speeds and accelerations. Submit sensor configuration file with each sensor's values and manufacturer/product datasheet link. Use realistic tolerances, not best-case datasheet values.

**R3** Model actual battery life and actual charging time for every battery-powered robot, drone and sensor.

**R4** At most 20 perception sensors across fixed and mobile devices. One commercial product counts as one, including its installed cameras, IMU, GPS or other built-in components. Fixed survey markers/fiducials/targets are not sensors. Do not count each built-in component as an additional commercial sensor.

**R5** Any combination of drones, humanoids, quadrupeds, rovers, arms on rails, gantries, fixed scanners etc. is allowed; no preferred platform class.

**R6** Any simulator (e.g. MuJoCo, Isaac Sim, Gazebo, another simulator). Full simulation must operate behind shareable link AND run locally from GitHub.

**R7** No STL shortcuts. At test time only hangar STL may be read by pipeline; no object vertices/faces to make, triangulate, seed points or replace search. Every point from simulated sensor measurement. Immediate disqualification for violation.

**R8** No simulator ground-truth robot/sensor positions in pipeline. Realistic sensing (e.g. SLAM, fiducials, noisy odometry) must estimate positions, and these estimates must stitch scans.

**R9** Submission must register individual scans and merge into one point cloud itself.

**R10** Fully autonomous from STL upload to cloud output. No manual driving or per-object adjustment.

**R11** Do not move or flip the object. Manipulation only to move sensors. Object collisions penalized; see planned-contact clarification.

**R12** Full codebase for review. Object STL geometry replacing search causes immediate disqualification. Do not share code with other participants; organizers compare submissions for duplicate code. Do not confuse explicitly permitted open-source libraries with prohibited participant code sharing.

**R13** Price-estimated BOM includes every robot, platform, sensor and added structure such as gantries, rails, pillars, mounts. Tentative structural estimates allowed. Justify each premium sensor/platform's cost versus benefit. All premium hardware justifications must be in BOM Notes column. Each hardware price has a source; reasonable estimates and secondhand prices allowed.

**R14** AI tools, LLMs and assistants paid/free, singly or combined are permitted; organizer supplies/pays no AI credits/subscriptions.

**R15** Open-source libraries, public APIs, hosts, online services, serverless/edge, cloud GPU/compute, managed DB and storage permitted.

**R16** Show real product models for EVERY robot, drone, platform and sensor using URDF or equivalent simulator format (MJCF, USD etc.), recognizable real shape, links and joints. Spheres/boxes/simple substitutes unacceptable. Show actual joint movement, flight, mobile paths, each sensor FOV and each fiducial position. Low frame rate permitted.

**R17** Detect EVERY collision of any system part with object, hangar, or another robot. Show it in 3D when it occurs; run log records time and touching parts. Passing through object/walls without consequences unacceptable. Object collision penalized; no published numerical penalty.

## FAQ DETAIL (APPLIES TO ALL SUBMISSIONS)
- Humanoid/quadruped legs, arms and joints move as it walks; sliding a model without limb motion unacceptable. Arm, rover, gantry and pan-tilt joints also respect actual joint limits/speeds.
- Drone full flight with real roll/pitch/yaw at each step; show takeoff, landing, returns to charger. Propellers need not spin.
- Show each mobile robot/drone/mobile sensor trajectory as a line in 3D; if planner creates a path before motion, show planned path too. Reviewer can follow full start-to-end movement.
- Fixed/mobile sensor real model at actual mount; FOV visible while recording (frustum/cone acceptable). Fixed lidars/scanners/external cameras and all fiducials shown; agree with sensor config and BOM.
- Low rendering/frame or recorded pose sample rate allowed if movement remains followable. Simulated time still obeys real hardware speeds; do not use playback time as scan time.
- Simulator MAY load object STL for scene generation, simulated measurements and collision detection. Planner, registration and cloud code MUST NOT read it; those consume only simulated data and estimated poses. Audit this data boundary, not merely file extension strings.
- Planned object contact is allowed, without penalty, e.g. crawler wheels/tracks on surface. System write-up identifies intended touching parts. Unplanned contact (body impact, falling robot etc.) remains collision; detect/show/log. Never move/flip object.
- Timing score compares other entries, GMR internal baselines, and hardware cost (e.g. cost/time ratio). NO published timing formula. Long scan time can still score well with creative, cost-effective hardware. Write-up explains hardware and scan-plan reasoning.

## SIX REQUIRED DELIVERABLES, AT HOUR 48

**D1** BOM PDF: each robot/platform/sensor by make/model, price estimate, source for each price; each added structure with tentative estimate. Use reference BOM format.

**D2** Cost-benefit justification for each premium hardware item in Notes column of that SAME BOM PDF, not separate file.

**D3** Sensor configuration IN GitHub: every sensor's FOV, range, resolution, noise, product datasheet URL.

**D4** GitHub full codebase and instructions to run full simulation locally, producing stitched PLY too.

**D5** Functional SHAREABLE SIMULATION:
  * Judges upload an STL, system runs, judges download resulting stitched PLY.
  * Remains live 120 hours AFTER submission (do not confuse with 48-hour challenge duration).
  * Either background mode with completion report by email or download, OR live mode with fast-forward control. Do not require both.
  * Required real models/movement/paths/FOV/fiducials per R16 and FAQ.
  * Collision detection, visual display and run logging per R17.

**D6** Short system write-up appended to END of BOM PDF: architecture, scan strategy, position-estimation method, scan registration/merging method. Identify planned contact parts when applicable.
OPTIONAL: Demo video or recorded run, upload or cloud-storage link. It may inform presentation assessment, but absence is not mandatory noncompliance.

The sample BOM lists item, make/model, quantity, unit price, extended price, basis, source and notes. It shows grouped subtotals, a total, assumptions and exclusions. It excludes the existing crane and includes the cost of modifications. GMR does not prescribe a total budget or a particular architecture.

## SUBMISSION FORM DETAILS
Required: GitHub repository URL; simulation website URL; BOM (upload PDF or link to BOM PDF in repository); full name; email.
BOM upload: PDF, <=10 MB.
Optional video upload: MP4, MOV, WebM <=20 MB; larger video via link.
Optional portfolio/personal site, LinkedIn, X, GitHub profile, resume. Resume PDF <=5 MB and may be omitted if already supplied.
Complete the form, select **Check submission**, review it, then select **Send submission**. A submission ID appears on the page and by email. Checklist selections stay in the browser.
The 48-hour window starts at first sign-in.

## OFFICIAL SCORING, 100 TOTAL

**Coverage 30** — percentage of ground-truth OBJECT surface within 3 mm of a submitted point, including occluded areas. Use surface area coverage, not point count. Hangar floor/walls do not count. Points >100 mm from truth are excluded by judges; points >3 mm up to 100 mm do NOT cover surface but do enter RMS point error. Do not conflate RMS point-to-surface error with pose/alignment RMS.

**Creative hardware/sensor use 25** — fitness to task, BOM, cost, premium-item justification, cost-effectiveness.

**Time to full scan 20** — simulated time start to complete point cloud acquisition, actual speeds/accelerations, battery and charge; post-scan stitching/cleaning excluded. If full coverage not reached, say so and report elapsed scan time; do not label stopping time as time to full scan.

**Output quality 10** — registration accuracy, noise, duplicate points, uniform density, alignment across platforms.

**Solution presentation 15** — clarity of write-up, demo, simulation link, ease of running/examining result.
Other explicit scrutiny: realistic tolerances; cross-platform registration; planning in unseen geometry; unseen objects with varying poses; sourced reasonable hardware prices.
STL shortcuts or using object geometry to replace search result in immediate disqualification. Object collisions incur an unspecified penalty.

The [Results page](https://gmr-hack-26.vercel.app/results) and illustrative scorecard display coverage at 100 mm. The brief explicitly requires 3 mm for scoring. Track these separately. The illustrative scorecard is not a grading formula.

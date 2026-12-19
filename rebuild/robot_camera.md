# D435 onboard view

## 2026-12-17 | Display implementation and dry runs

**Whole-object coverage within 3 mm was not measured here.** These checks exercise a display. The [fixed acquisition](hardware.py), [mobile sensor geometry](mobile_rig.py) and [rover inventory](mobile_config.json) were not changed. Camera frames supply no input to planning, reconstruction, registration or scoring.

### Hardware boundary

One D435 in the [industrial RB-KAIROS](https://robotnik.eu/products/mobile-manipulators/rb-kairos/) reference model, with the [manufacturer camera Xacro](https://raw.githubusercontent.com/RobotnikAutomation/robotnik_sensors/0b86070f82b588cae5dd3abfe36fb6e478b7807e/robotnik_sensors/urdf/depth/intel_realsense_d435.urdf.xacro), [Robotnik model sources](mobile_assets/sources.json), [RealSense D430 family](https://www.realsenseai.com/product-family/430-series/) and [store listing](https://store.realsenseai.com/buy-realsense-depth-camera-d435.html) reviewed 2026-12-17. The variant is the vendor model reference. GAP on exact shipping revision, physical calibration and industrial suitability for this installation. The listing link was not independently retrievable on this check. The existing [BOM](bom.json) includes an RGB-D product in the rover package. No extra camera, hardware cost or stereo sub-camera count is added.

The nominal depth origin is (0.3685, 0.020, 0.37762) m in the rover floor frame, or (0.3685, 0.020, 0.25062) m relative to the chassis body origin. The Xacro depth frame is coincident with the sensor link, optical +Z forward, +X right and +Y down. MuJoCo uses chassis +X forward, +Z up and −Y right for display. The color imager has a separate physical offset. This is a **color rendering through the depth viewpoint**, not a measured RGB stream, actual depth data, or a model of the D435 color imager.

The manufacturer depth FOV is 87° × 58°. At 360 display rows, a square-pixel perspective projection needs 616.31 columns, rounded to 616 for an even H.264 frame. The resulting horizontal FOV differs by under 0.05°. The measured depth module's sampling resolution, noise and range are independent. The visualization shows surroundings beyond the sensing range. Its display-only clipping interval is 0.035–160 m. No lens distortion, image noise, exposure or photographic textures are claimed. Adjustable display colors and lighting are applied to the renderer's scene copy only. Backface culling is off for the enclosed building. Only group 0 is displayed. This hides the self housing and collision helpers. No hand-authored object landmarks or viewpoints drive the camera.

### Live producer

[RobotCamera](robot_camera.py) uses the official MuJoCo Renderer on the physics thread. Instantiate RobotCamera(model, data, out_dir) once in a fresh output directory. Call capture(t, force=False) after forward kinematics at sensing ticks and force=True at stops. Close via finally. At 10 Hz sensing it normally renders 5 frames per simulated second, skipping duplicate timestamps. Both MuJoCo eyes receive the same pose to avoid interocular offsets. Pygame encodes the current render directly into JPEG. No stored run or mesh is loaded by the producer. The writer publishes a unique time-stamped image first, then atomically replaces camera/latest.jpg and camera/latest.json individually. Each metadata record contains the zero-based frame, time in seconds and immutable file name. To match an exact time, use the file in that record. On Windows retry a transient file-sharing error on a subsequent poll. The closed camera/index.json lists frames in time order. No simulation pose is written.

From the project root using .venv-rebuild/Scripts/python.exe as python:

    python -m unittest rebuild.test_robot_camera -v
    python -m rebuild.camera_video RUN_DIRECTORY OUTPUT.mp4 --speed 5

[Exporter](camera_video.py) uses FFmpeg on PATH, the existing local FFmpeg binary, or --ffmpeg. It encodes H.264 4:2:0, fast-start MP4 at 25 fps. Hold captured images until their next timestamp, with one final capture period, scaled by playback speed. No interpolated views. A complete decode check precedes publication to the specified new local path. No dependencies added and no old simulation code executed.

### Evidence

- A controlled diagnostic of the actual 787 physics scene at nominal launch with 12 test yaw values produced 12 distinct JPEG hashes in 0.428 s, excluding setup. Visually checked first and last. Their changing view includes aircraft, gear and hangar interior. The [local test directory](../.rebuild-runs/camera-vt784n7b/) holds the diagnostic only. It is not the requested autonomous flight-line evidence. The local FFmpeg 9.0.2 libx264 binary encoded and decoded 12 frames at 5× playback, 0.48 s and 44,190 bytes.
- [Worker test](test_robot_camera.py) passed in 0.708 s on the shared environment. Checked the actual rig, time-sampled views, optical transform under a 90° turn, visibility of an independently placed test object, display FOV, unchanged physics state and colors, forced and duplicate captures, atomic artifacts, close and refusal to overwrite.
- A separate 30-frame concurrent read check initially hit a Windows PermissionError opening latest.jpg during replacement. The consumer retried on a later poll. The rerun decoded both JPEG paths during 22 live polls with 22 distinct IDs and zero retries in that run, and the final index contained 30 frames. The runner filename expression matched. The immutable file named by metadata is preferred for synchronized readers. No direct server or browser test by this workstream.

### 2026-12-17 | Match the simulated sensor mount and test both hooks

The initial renderer used nominal extrinsics. The [depth sensor](mobile_scan_sensor.py) now adds deterministic mount translation and angular offsets. The renderer obtains an independent instance of the same Exposure defaults for that draw only, never consuming the scanner RNG stream. A change to the scanner seed or factory must also be reflected here. The worker test passed again in 0.547 s with a direct check against the mean direction of the four central depth rays and their origin, including a 90° yaw. The [viewer](onboard.js) reads the immutable file named in metadata. The [status endpoint](web.py) already tolerates a transient Windows metadata read error.

A separate half-second stationary diagnostic instantiated both [execution hooks](mobile_physics.py) together using temporary copies of the historic 787 fixed run's scan.ply and run.json. Verified the camera and scanner mount offsets matched, advanced MuJoCo by 100 steps through 0.5 s and called both producers at 10 Hz. Three frames indexed at 0, 0.2 and 0.4 s, fusion.json was present and the encoder decoded the 11,435-byte local 1× diagnostic successfully. The temporary check was discarded and no historical files were changed. This checks compatibility only. No autonomous footage or coverage inferred.

## 2026-12-17 | Native 787 onboard recording

Whole-object coverage within 3 mm was not evaluated by the renderer. This is display evidence from the completed autonomous run [9df44b140669ff42fb2dad1a](../.rebuild-runs/9df44b140669ff42fb2dad1a/summary.json), independent of offline scoring. The local status endpoint reported fixed acquisition, advancing camera frames and six plans as execution progressed, then completion. The run summary and fusion counts agree at 206,359 fixed + 201,117 mobile = 407,476 merged returns. These counts cannot establish accuracy.

[MP4 at 5×](../output/video/787-onboard-9df44b14-5x.mp4) and [unaltered thumbnail](../output/video/787-onboard-9df44b14-5x.jpg) come from the [archived onboard images](../.rebuild-runs/9df44b140669ff42fb2dad1a/camera/index.json). The thumbnail matches frame 250 at 50.0 s simulation / 10.0 s playback byte for byte. The original run directory was read only. MuJoCo provided a simulated optical view, using the D435 depth perspective with artificial surface colors. No physical camera or replayed demo. Windows recorded nonzero GPU 3D activity for the live Python worker PID 34172 during the run. The adapter was not established. The post-run encoder used CPU libx264. No extra installation or scoring change was needed.

    .venv-rebuild/Scripts/python.exe -m rebuild.camera_video .rebuild-runs/9df44b140669ff42fb2dad1a output/video/787-onboard-9df44b14-5x.mp4 --speed 5 --fps 50

For a new export use a fresh target. The exporter now accepts --fps and uses the recorded mobile duration for the last frame when available. Default 25 fps at 5× could skip short stop intervals. For this run, each output tick represents 0.1 s of simulation. All 1,329 original frames from 0 to 265.2 s appear. Hold 1,324 frames for two ticks each and five for one tick each, including the final hold to 265.3 s. No interpolated views. FFmpeg 9.0.2 fully decoded 2,653 frames, H.264 High 616 × 360 progressive, 50 fps, 53.06 s, 2,972,586 bytes. Fast start confirmed with moov at byte 36 preceding mdat at byte 32,745. Visually reviewed eight source images including inspection stops.

SHA-256 for audit

- Index 8a72cd0de7f13ce0a706e8572692e5188a186153e622d60a2ad929d6c380dd36
- Movie f2377e9038ab1e45f894c443bd27c569e33ad3a73256cfeb1e17dcbe0ebd88d8
- Still 71c2455176425c15676fd9e95ff7de4d7ea2499b583956cc95f6c36790a4a5a7

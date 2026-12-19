# RB-KAIROS Safety drive and charging specifications

Local draft · 17 December 2026 · Unsent

**Subject** — RB-KAIROS Safety, 58 Ah charging time and motion limits for simulation

Hello Robotnik technical team,

We’re modeling the RB-KAIROS base without an arm, identified by Génération Robots as Safety variant **404396-2075**, article **A-000000-07969**. Our reference is the 115 kg platform with the standard 100 kg Mecanum option, four braked 500 W motors, 48 V 58 Ah battery and supplied automatic charging station. Could you confirm the matching product and controller revision and provide a datasheet, manual or parameter export covering the following?

1. **Charging and operating time.** What pack and dock models ship together? Please specify typical time from the normal low-battery threshold to charge complete, both SOC endpoints and whether the base stays powered. What duty, payload and temperature support the published maximum of 12 hours? Is a typical runtime available for low-speed indoor inspection with the stock computer and Safety sensors enabled?
2. **Motion limits.** On level concrete, with no added load and with the rated 100 kg centered load, what are the enabled forward, reverse and lateral speeds, acceleration and service braking limits, yaw rate and angular acceleration, and per-wheel speed and acceleration limits? Please identify any combined translation and rotation limit, controller ramp, update interval and protective-stop deceleration separately.
3. **Geometry.** Which effective wheel radius, track and wheelbase apply to this variant? The reference description uses 127 mm, 518 mm and 430.56 mm. The public ROS 2 simulation profile uses 110 mm, 470 mm and 458 mm.

If available, please include the installed safety scanner and IMU model numbers and a mounting drawing for those sensors and the D435f depth camera.

Thank you.

## Local references

[Dealer variant](https://www.generationrobots.com/en/404396-rb-kairos-indoor-autonomous-mobile-robot-2075.html#/527-version-safety) · [January 2026 product sheet](https://static.generation-robots.com/media/robotnik-datasheet-rb-kairos-en.pdf#page=2) · [Robotnik platform](https://robotnik.eu/products/mobile-manipulators/rb-kairos/) · [ROS 2 simulation limits](https://github.com/RobotnikAutomation/robotnik_simulation/blob/8273bc97470c6c4ec532b4223f0af0e0ab18e644/robotnik_gazebo_ignition/config/profile/rbkairos/rbkairos_ros2_control.yaml) · [Recorded offer and geometry](gst-audit-2026-12-17/hardware-evidence.json)

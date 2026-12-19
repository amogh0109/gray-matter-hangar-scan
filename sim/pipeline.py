"""Client side. No simulator state, object geometry or hit labels."""

import numpy as np


# Surveyed launch mark, also used as the prior for dead reckoning.
START = (-29.0, -20.0, 0.0)
SPEED = 0.18
PROFILE_HZ = 40 / 17
STEP_DEG = 0.25
ANGLES = np.deg2rad(np.arange(-2.0, 182.01, STEP_DEG))
RANGE = (0.1, 30.0)
MOUNT_RISE = 0.12


def plan(profile_hz=PROFILE_HZ):
    """Open-loop commands (time, travel increment, turn increment), SI units."""
    # Rounded perimeter, then a left/right S into the central aisle.
    radius = 8.0
    corner = radius * np.pi / 2
    lengths = np.array([58, corner, 24, corner] * 2 + [corner, 6, corner, 38])
    boundaries = np.cumsum(lengths)
    distance = boundaries[-1]
    ramp = 2.0
    n = int(np.ceil((distance / SPEED + ramp) * profile_hz))
    t = np.arange(n + 1) / profile_hz
    velocity = distance / (t[-1] - ramp)
    # Integrate trapezoidal speed profile, starting and stopping at rest.
    s = velocity * (t - ramp / 2 + np.maximum(ramp - t, 0)**2 / (2 * ramp)
                    - np.maximum(t - t[-1] + ramp, 0)**2 / (2 * ramp))
    yaw = sum(np.clip(s - start, 0, corner) / radius for start in boundaries[:8:2])
    yaw += np.clip(s - boundaries[7], 0, corner) / radius
    yaw -= np.clip(s - boundaries[9], 0, corner) / radius
    return t, np.diff(s), np.diff(yaw)


def estimate(encoder, gyro):
    """Integrate wheel distances and incremental gyro angles from the launch prior."""
    x, y, heading = START
    yaw = heading + np.r_[0, np.cumsum(gyro)]
    mid = yaw[:-1] + gyro / 2
    return np.column_stack((x + np.r_[0, np.cumsum(encoder * np.cos(mid))],
                            y + np.r_[0, np.cumsum(encoder * np.sin(mid))], yaw))


def beams(poses, mount, angles):
    """Transform lateral vertical fan, +Y through +Z to -Y, to world rays."""
    x, y, yaw = poses.T
    dx, dy, dz = mount
    c, s = np.cos(yaw), np.sin(yaw)
    centers = np.column_stack((x + c*dx - s*dy, y + s*dx + c*dy, np.full(len(x), dz)))
    dirs = np.empty((len(x), len(ANGLES), 3), dtype=np.float32)
    dirs[:, :, 0] = -s[:, None] * np.cos(angles)
    dirs[:, :, 1] = c[:, None] * np.cos(angles)
    dirs[:, :, 2] = np.sin(angles)
    return np.repeat(centers.astype('f4'), len(ANGLES), axis=0), dirs.reshape(-1, 3)


def register(poses, mount, ranges, background):
    """Reject mapped surfaces and integrate sensor returns in estimated frame."""
    origins, dirs = beams(poses, mount, ANGLES)
    candidate = np.flatnonzero(np.isfinite(ranges))
    rays = dirs[candidate]
    starts = origins[candidate]
    depth = ranges[candidate]
    expected = background(starts, rays)
    xyz = starts + rays * depth[:, None]
    # Guard band against pose/range error around floor and hangar fixtures.
    x, y, z = xyz.T
    # The mapped catwalks, wall structures and crane are outside this work bay.
    interior = (np.abs(x) < 38) & (np.abs(y) < 34) & (z > 0.10) & (z < 19)
    stairs = (x > 35.2) & (y > 24.0) & (z < 6.1)
    keep = (depth < expected - 0.25) & interior & ~stairs
    return xyz[keep], candidate[keep]

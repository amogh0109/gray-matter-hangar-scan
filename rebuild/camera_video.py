"""Encode actual indexed onboard JPEGs. Offline display only, no scene or pose access."""
import argparse
import json
import math
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory


def find_encoder():
    path = shutil.which("ffmpeg")
    if path:
        return path
    binaries = Path(__file__).resolve().parents[1]/".venv-film/Lib/site-packages/imageio_ffmpeg/binaries"
    for path in binaries.glob("ffmpeg*.exe"):
        return str(path)
    raise FileNotFoundError("Provide an FFmpeg executable with libx264 via --ffmpeg")


def export(run, target, *, speed=5., fps=25, ffmpeg=None):
    """Hold each original image until the next capture. Never synthesize intermediate views."""
    if not math.isfinite(speed) or speed <= 0 or fps < 1:
        raise ValueError("Expected positive speed and frame rate")
    source = Path(run) / "camera"
    target = Path(target)
    if target.exists():
        raise FileExistsError(target)
    index = json.loads((source / "index.json").read_text(encoding="utf8"))
    frames = index["frames"]
    if len(frames) < 2:
        raise ValueError("Need two or more real frames")
    times = [row["t"] for row in frames]
    if not all(math.isfinite(t) for t in times) or any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Invalid camera timestamps")
    # Use only immediate children of camera. No external files or command interpolation.
    files = [(source / row["file"]).resolve() for row in frames]
    if any(f.parent != source.resolve() or f.suffix != ".jpg" or not f.is_file() for f in files):
        raise ValueError("Missing or invalid frame")
    end = times[-1] + float(index["period_s"])
    summary = Path(run) / "summary.json"
    if summary.is_file():
        duration = json.loads(summary.read_text(encoding="utf8")).get("mobile_duration_s")
        if duration is not None and times[-1] < duration <= end + 1e-6:
            end = duration
    times.append(end)
    target.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=target.parent) as temp:
        output = Path(temp) / "camera.mp4"
        command = [ffmpeg or find_encoder(), "-loglevel", "error", "-nostdin",
                   "-f", "mjpeg", "-framerate", str(fps), "-i", "pipe:0",
                   "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "17",
                   "-movflags", "+faststart", "-metadata",
                   "title=MuJoCo onboard view | D435 depth frame | %gx simulation time" % speed,
                   str(output)]
        count = 0
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
            with encoder.stdin:
                for path, end in zip(files, times[1:]):
                    until = math.ceil((end - times[0]) * fps / speed - 1e-7)
                    if until > count:
                        data = path.read_bytes()
                        for _ in range(count, until):
                            encoder.stdin.write(data)
                        count = until
            if encoder.wait():
                raise RuntimeError("FFmpeg encoding failed")
        subprocess.run([command[0], "-nostdin", "-loglevel", "error", "-xerror", "-i",
                        str(output), "-f", "null", "-"], check=True)
        output.rename(target)
    return dict(source_frames=len(frames), first_s=times[0], last_s=times[-2],
                playback_s=count/fps, speed=speed, fps=fps, bytes=target.stat().st_size)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("target", type=Path)
    parser.add_argument("--speed", type=float, default=5.)
    parser.add_argument("--fps", type=int, default=25)
    parser.add_argument("--ffmpeg")
    args = parser.parse_args()
    print(json.dumps(export(args.run, args.target, speed=args.speed, fps=args.fps, ffmpeg=args.ffmpeg)))

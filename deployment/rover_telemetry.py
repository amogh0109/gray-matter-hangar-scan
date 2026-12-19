"""Opt-in judge presentation observer around the frozen R11 entry point."""
import json
from pathlib import Path
import sys
import time


def run():
    from rebuild.r08_motion import Motion
    from rebuild.r11_runner import main

    args = sys.argv[1:]
    job = Path(args[args.index("--job") + 1])
    original = Motion._log
    previous = 0.0

    def publish(self, mode):
        nonlocal previous
        original(self, mode)
        now = time.monotonic()
        if now - previous < 0.5:
            return
        previous = now
        root = job / "motion"
        if not root.is_dir():
            return
        temporary = root / "display-trace.tmp"
        try:
            temporary.write_text(json.dumps(self.trace[-32:]), encoding="utf-8")
            temporary.replace(root / "display-trace.json")
        except OSError:
            # Visualization cannot stop or steer acquisition.
            pass

    Motion._log = publish
    try:
        return main(args)
    finally:
        Motion._log = original


if __name__ == "__main__":
    if run() is False:
        raise SystemExit(1)

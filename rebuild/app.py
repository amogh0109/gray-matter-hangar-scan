"""Launch the desktop viewer, a bounded batch job or the loopback upload UI."""
import argparse
from pathlib import Path
import secrets
import os

from .runner import DEPTH_PROFILES,REFERENCE,MOBILE_PROFILES,RUNS, PROFILES, run, refresh_motion, storage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--web", action="store_true")
    mode.add_argument("--scan", type=Path, metavar="OBJECT.STL")
    mode.add_argument("--replay", type=Path, metavar="RUN_DIRECTORY")
    parser.add_argument("--port", type=int, default=5186)
    parser.add_argument("--layout", choices=("raised-nine","trial-upright","trial-dense16","trial-p40","trial-p40-gst","trial-p40-gst-multi"),
                        help="Preinstalled full-native engineering layout, selected before any measurements")
    parser.add_argument("--profile", choices=PROFILES, default="1/1")
    parser.add_argument("--mobile-profile",choices=MOBILE_PROFILES,default=REFERENCE)
    parser.add_argument("--depth-noise-profile",choices=DEPTH_PROFILES,default="legacy")
    parser.add_argument("--out", type=Path, help="Fresh directory for --scan")
    stage = parser.add_mutually_exclusive_group()
    stage.add_argument("--fixed-only", action="store_true", help="Acquire and hash fixed measurements only")
    stage.add_argument("--resume-stage", type=Path, help="Verify and reuse a completed fixed stage, then execute rover")
    stage.add_argument("--refresh-from",type=Path,help="Local motion-only rerun using fixed evidence from a previous job")
    parser.add_argument("--snapshot", type=Path, help="Write a desktop PNG and exit")
    parser.add_argument("--at", type=float, default=0, help="Initial replay time in simulated seconds")
    parser.add_argument("--view", default="home", choices=["home","rover","top","cloud","contact"]+[f"S{i:02}" for i in range(1,21) if i!=10])
    args = parser.parse_args()
    from .runner import local_cache
    local_cache()
    if args.layout:
        if args.profile!="1/1":
            parser.error("--layout applies only to full native scans")
        os.environ["GRAYMATTER_LAYOUT"]=args.layout
    if (args.refresh_from or args.fixed_only or args.resume_stage) and not args.scan:
        parser.error("Fixed acquisition and resume options require --scan")
    from .runner import mobile_settings,read_json
    mobile_settings(args.mobile_profile,args.depth_noise_profile)
    stage_path=args.resume_stage or args.refresh_from
    if stage_path and read_json(stage_path/"run.json").get("depth_noise_profile","legacy")!=args.depth_noise_profile:
        parser.error("Select the recorded depth profile for this stage")
    if args.web:
        from .web import serve
        serve(args.port,args.mobile_profile,args.depth_noise_profile)
    elif args.scan:
        out = args.out or storage(args.profile) / secrets.token_hex(12)
        if args.resume_stage:
            print(refresh_motion(args.scan, args.resume_stage, out, staged_profile=args.profile),out.resolve())
        elif args.refresh_from:
            print(refresh_motion(args.scan, args.refresh_from, out),out.resolve())
        else:
            print(run(args.scan, out, profile=args.profile, fixed_only=args.fixed_only,mobile_profile=args.mobile_profile,depth_noise_profile=args.depth_noise_profile), out.resolve())
    else:
        from .desktop import desktop
        desktop(args.replay, args.view, args.snapshot, args.profile, args.at,args.mobile_profile,args.depth_noise_profile)


if __name__ == "__main__":
    main()


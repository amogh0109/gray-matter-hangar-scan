"""Create a standalone local Markdown audit from immutable offline measurements."""
from pathlib import Path
import argparse
import datetime
import hashlib
import json

HERE=Path(__file__).resolve().parent
HISTORY=HERE/'history'


def read(path):
    return json.loads(path.read_text(encoding='utf8'))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def mm(value):
    return 'unknown' if value is None else f'{value*1000:.3f}'


def audit_row(name,score):
    c=score['coverage']
    p=score['points']
    if p['accepted']+p['dropped']!=p['total'] or score['samples']!=1000000 or score['seed']!=42:
        raise ValueError('Unexpected totals')
    values=[]
    for key in ('3mm','100mm'):
        h=c[key]['hits']
        if abs(c[key]['percent']-h/10000)>1e-10:
            raise ValueError('Inconsistent hits')
        values.append(f"{h/10000:.4f}% ({h:,})")
    return (f"| {name} | {values[0]} | {values[1]} | {p['accepted']:,} / {p['total']:,} | "
            f"{p['dropped']:,} | {p['rms_point_to_mesh_mm']:.4f} |")


def section(path,root):
    pair=read(path)
    base=HISTORY/pair['baseline']
    fixed=read(base)
    p=fixed['provenance']
    if (digest(base)!=pair['baseline_sha256'] or fixed['fixed']!=pair['fixed']
            or fixed['mesh_sha256']!=pair['mesh_sha256']
            or p['fixed_reconstructed']!=pair['provenance']['fixed_reconstructed']
            or fixed['sources'][0]['sha256']!=pair['sha256']['scan.ply']):
        raise ValueError('Unpaired or modified snapshot')
    motion=pair['motion']
    folder=root/pair['run']
    summary=read(folder/'summary.json')
    if (digest(folder/'mobile.json')!=motion['log_sha256']
            or summary['merged_sha256']!=pair['sha256']['merged.ply']
            or summary['fixed_stage']!=fixed['run']):
        raise ValueError('Motion or cloud record changed')
    supported='support_audit' in p
    layout=p['layout']
    name='GST tripod assembly' if supported else 'Head-only engineering trial'
    fit=pair['fit']
    mobile=pair['mobile_point_errors']
    g=pair['gain']
    changes=[]
    for key in ('3mm','100mm'):
        delta=pair['merged']['coverage'][key]['hits']-pair['fixed']['coverage'][key]['hits']
        if g[key]['additional_hits']!=delta:
            raise ValueError('Gain mismatch')
        changes.append(f"{delta/10000:+.4f} percentage points ({delta:+,} hits)")
    lines=[
        f"## {name} · {layout}",
        "",
        "| Cloud | Within 3 mm | Within 100 mm | Accepted / retained | Excluded | RMS mm |",
        "|---|---:|---:|---:|---:|---:|",
        audit_row('Fixed',pair['fixed']),audit_row('Fixed plus rover',pair['merged']),
        "",
        f"Adding the rover changed coverage by {changes[0]} at 3 mm and {changes[1]} at 100 mm.",
        f"The rover contributed {mobile['total']:,} retained points. Of those, {mobile['accepted']:,} passed the surface cutoff "
        f"and {mobile['dropped']:,} were excluded. Accepted mobile RMS was {mobile['rms_point_to_mesh_mm']:.4f} mm.",
        "",
        f"Motion ended with **{motion['status']}** after {motion['duration_s']:,.2f} simulated seconds and "
        f"{motion['executed_distance_m']:,.3f} m. The archive contains {pair['provenance']['full_depth_images']} "
        f"verified native depth images and {summary['camera_frames']:,} playback frames. "
        f"Fixed computation took {summary['fixed_processing_wall_s']:,.3f} s. Mobile processing took "
        f"{summary['resume_processing_wall_s']:,.3f} s. These are computer times.",
        "",
        f"Registration checked {fit.get('held_out',0):,} withheld anchors. Mean clipped residual was "
        f"{mm(fit.get('before_m'))} mm before and {mm(fit.get('after_m'))} mm after. "
        "This diagnostic caps errors and missing matches at 90 mm. It does not measure absolute pose error.",
    ]
    if 'accepted_frames' in fit:
        lines.append(f"{fit['accepted_frames']} views used a validated correction. "
                     f"{fit['odometry_frames']} stayed on wheel odometry. These may carry substantial drift.")
    for test in sorted((root/'offline-audit').glob('continuity-*-check.json')):
        d=read(test)
        if d['run']!=pair['run'] or d['source_sha256']!=digest(folder/'fusion.json'):
            continue
        before=d['before']
        metric=d['unused_depth']['mean_mm']
        lines.extend(['',f"**Registration risk.** Of {d['links']} consecutive pose links, "
                      f"{before['over_3sigma_xy']} exceeded three assumed translation scales "
                      f"and {before['over_3sigma_yaw']} exceeded three yaw scales. "
                      "A separate continuity fit reduced motion discrepancies. On unused depth pixels, "
                      f"mean adjacent-view disagreement changed from {metric['registered']:.3f} "
                      f"to {metric['proposed']:.3f} mm with a 90 mm cap. "
                      "This offers no clear geometric improvement. That fit was excluded from every score."])
        break
    if supported:
        support=p['support_audit']
        lines.extend(['',f"The fixed-stage geometry check assessed {support['planned_count']} planned pad seats "
                      f"and logged {support['raw_count']} raw contact events separately. "
                      f"Seat verification {'passed' if support['verified'] else 'failed'}. "
                      f"Unexpected fixed contacts numbered {len(support['collisions'])}."])
        if motion.get('support_audit'):
            seats=motion['support_audit']
            lines.append(f"The mobile scene repeated the seating check on {seats['planned_count']} pads "
                         f"and recorded {seats['raw_count']} raw events. "
                         f"Matching fixed-stage seating was {'confirmed' if seats['fixed_stage_match'] else 'unconfirmed'}.")
        if motion.get('gst_filter'):
            filt=motion['gst_filter']
            lines.append(f"The D435 support gate excluded {filt['rejected_before_foreground']:,} candidate pixels "
                         "around estimated tripod positions. It can also remove nearby object returns.")
    else:
        lines.extend(['','This scene models the scanner heads without their physical tripods. '
                         'Its score belongs only to this geometry.'])
    lines.extend(['',f"The motion log contains {len(motion['collisions'])} confirmed rover collisions "
                  f"and {len(motion['hull_stops'])} unresolved hull stops."])
    for event in motion['collisions']+motion['hull_stops']:
        lines.append(f"- {event.get('kind','Contact')} at {event['time']:.3f} s between "
                     f"{' and '.join(event['parts'])}.")
    prefix=f"../../.rebuild-runs/{pair['run']}"
    links=[('Fixed PLY','scan.ply'),('Merged PLY','merged.ply'),('Motion log','mobile.json'),
           ('Registration log','fusion.json'),('Camera index','camera/index.json')]
    if supported:
        links.extend([('Fixed seats','physics-seating.json'),('Mobile seats','mobile-physics-seating.json')])
    local=' · '.join(f'[{label}]({prefix}/{file})' for label,file in links if (folder/file).is_file())
    lines.extend([
        '',f"Fixed stage `{fixed['run']}` · [verified snapshot](../history/{base.name})",
        '',f"Paired stage `{pair['run']}` · [verified snapshot](../history/{path.name})",
        '',local,
        '',f"Fixed PLY SHA-256 `{pair['sha256']['scan.ply']}`",
        '',f"Merged PLY SHA-256 `{pair['sha256']['merged.ply']}`",
        '',f"Paired audit SHA-256 `{digest(path)}`",
        '',f"Offline audit ended {pair['time']}. Pair verification took {pair['processing_wall_s']:.3f} s."
    ])
    return lines


def report(paths,root):
    latest=read(paths[-1])
    c=latest['merged']['coverage']
    passed=c['3mm']['hits']>900000 and c['100mm']['hits']>990000
    lines=['# Boeing 787 · Whole-object scanning audit','',
           f"**The latest pair reached {c['3mm']['percent']:.4f}% within 3 mm and "
           f"{c['100mm']['percent']:.4f}% within 100 mm.** "
           +('Both strict numerical targets passed.' if passed else 'At least one strict target was missed.'),
           '','Local simulation results only. Hardware qualification and organizer review remain open. '
           'Each row uses the complete reference surface, including hidden areas. '
           'Only the rover observations from the matching installation are combined with its fixed cloud.']
    for path in paths:
        if read(path)['mesh_sha256']!=latest['mesh_sha256']:
            raise ValueError('Mixed reference objects')
        lines.extend(['']+section(path,root))
    lines.extend([
        '','## Evaluation and evidence','',
        'An isolated CPU evaluator used libigl and SciPy after measurement. For each trial, the evaluator '
        'checked the sealed fixed PLY against every recorded ray ID, range, angle table and estimated pose. '
        'It reconstructed every retained D435 point from its stored native depth pixel and estimated pose, '
        'verified the raw image hashes and checked the merged file in fixed-then-mobile order. '
        'Sample membership caches stay offline. No evaluator outputs go to navigation or registration.',
        '',
        'The reference is the Boeing 787 STL in original world metres with no fitted transform. '
        'One million whole-surface samples use triangle-area weighting and seed 42. '
        'Each retained point over 100 mm from the closest reference triangle is excluded. '
        'Coverage counts each reference sample once if its nearest accepted point is within the inclusive '
        'radius. RMS is the root mean squared distance from accepted points to reference triangles. '
        'The targets are strictly above 90% at 3 mm and strictly above 99% at 100 mm.',
        '',f"Reference SHA-256 `{latest['mesh_sha256']}`",
        '','## Scope and unresolved validation','',
        'Sixteen upright Leica ScanStation P40 instruments, S01–S09 and S11–S17, use 80,555 × 32,446 '
        'logical cells per head. Four perception slots are reserved for the rover. '
        'The D435 acquires 1,280 × 720 depth at stationary observations. '
        'The nominal P40 Normal 120 m scan time is 54 min 06 s per scanner before setup and transfer. '
        'The simulation assumes concurrent operation. Battery condition, charge scheduling and controller '
        'overhead need physical validation.',
        '',
        'P40 row count, seam phase, range bias, noise interpolation, reflectance and dropout are modeling '
        'assumptions. Center rays omit finite spot size and mixed returns. D435 intrinsics, mounting and '
        'depth errors need calibration. Wheel slip and incomplete observation overlap can degrade registration. '
        'Operational triggering, fleet availability, deck load, mechanical stability and safe stop behavior '
        'require separate validation. A hull stop is unresolved unless physical overlap is established.',
        '',
        'Project evidence includes [P40 configuration](../../research/industrial/p40-used.json), '
        '[support assumptions](../../research/industrial/p40-gst.md), [mobile notes](../../rebuild/mobile_scan_notes.md), '
        '[fixed verifier](../stream_pipeline.py) and [paired verifier](../stream_delta.py). '
        'The local archive uses the stage IDs above. The fixed stage retains scan.ply, run.json, evidence '
        'and fixed-stage.json. The paired stage retains mobile.ply, merged.ply, fusion.json, mobile.json, '
        'depth images and camera playback. This report contains no raw geometry or externally published links.'
    ])
    return '\n'.join(lines)+'\n'


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('snapshots',nargs='+',type=Path)
    p.add_argument('--root',type=Path,default=Path('F:/GrayMatter-runs'))
    args=p.parse_args()
    content=report(args.snapshots,args.root)
    dest=HERE/'reports'/(datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-787-p40.md')
    dest.parent.mkdir(exist_ok=True)
    with dest.open('x',encoding='utf8') as f:
        f.write(content)
    if dest.read_text(encoding='utf8')!=content:
        raise ValueError('Report readback failed')
    print(dest)

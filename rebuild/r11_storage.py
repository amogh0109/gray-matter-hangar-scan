"""Measured conservative admission estimates; per-block volume reserves unchanged."""
import json
import math
import shutil
from pathlib import Path
from .r08_capture import digest,require

ROOT=Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'research/industrial/release11/compression-allocation-audit.json'
RETENTION=ROOT/'research/industrial/release11/retention-budget-evidence.json'


def runtime_environment(primary,cuda):
    """Keep new external-volume job scratch and compiler caches on that volume."""
    from .r10_manual import environment
    from .r10_native_capture import VOLUMES,FLOOR,PRIMARY_SPARE
    env=environment(cuda)
    primary=Path(primary).resolve(strict=True)
    if primary in VOLUMES:
        return env
    require(primary.is_dir() and shutil.disk_usage(primary).free>FLOOR+PRIMARY_SPARE,
            'External runtime storage reserve unavailable')
    scratch=primary/'r11-runtime'
    scratch.mkdir(exist_ok=True)
    require(scratch.is_dir() and scratch.resolve()==scratch,'Aliased R11 runtime directory')
    for name in ('temp','cuda','warp'):
        directory=scratch/name
        directory.mkdir(exist_ok=True)
        require(directory.is_dir() and directory.resolve()==directory,'Aliased R11 runtime subdirectory')
    env.update(TEMP=str(scratch/'temp'),TMP=str(scratch/'temp'),TMPDIR=str(scratch/'temp'),
               CUDA_CACHE_PATH=str(scratch/'cuda'),WARP_CACHE_PATH=str(scratch/'warp'))
    return env


def configuration(extra=(),primary=None,output=None,external_only=False):
    """Choose a primary destination explicitly, with optional new volume authorization."""
    from .r10_native_capture import VOLUMES
    supplied=[Path(p) for p in extra]
    if output is not None:
        output=Path(output)
        require(output.is_absolute() and output.is_dir(),'Output volume must be an existing absolute directory')
        if primary is not None:require(Path(primary)==output,'Conflicting primary and output volume directories')
        if output not in supplied and (external_only or output not in VOLUMES):supplied.append(output)
        primary=output
    selected=Path(primary) if primary is not None else VOLUMES[0]
    storage=profile(supplied,external_only)
    require(str(selected.resolve()) in storage['storage_roots'],'Primary output directory is not an authorized volume root')
    return selected.resolve(),supplied,storage


def profile(extra=(),external_only=False):
    from .r10_native_capture import authorized_roots
    measured=json.loads(EVIDENCE.read_bytes())
    require(measured['heads']==30 and measured['raw_sample_bytes']==300_000_000 and
            0<measured['weighted_fraction']<=measured['worst_sample_fraction']<.5,'Unexpected native compression evidence')
    # One global estimate for any upload, not per-object or per-station tuning.
    # 20% growth in the largest prior raw head, eight percentage points above
    # the worst sampled ratio, rounded up plus a further 10 MB allowance.
    ratio=measured['worst_sample_fraction']+.08
    forecast=measured['largest_head_raw_bytes']*1.2*ratio
    head=math.ceil(forecast/10_000_000)*10_000_000+10_000_000
    # Full navigation float32 range grid plus four float64 angle vectors,
    # pose, ZIP entries and conservative deflate/metadata allowance.
    cols,rows=80555,32446
    ncols,nrows=len(range(8,cols,16)),len(range(8,rows,16))
    nav_raw=ncols*nrows*4+(cols+rows+ncols+nrows)*8+4096
    nav=math.ceil((nav_raw*1.002+1_000_000)/1_000_000)*1_000_000
    require(nav>=measured['largest_nav_raw_bytes'],'Navigation admission under observed size')
    roots=authorized_roots(extra,not external_only)
    return dict(head_allowance=head,nav_allowance=nav,forecast_raw_growth=1.2,
        additional_storage_roots=[str(p) for p in extra],storage_roots=[str(p) for p in roots],external_only=external_only,
        forecast_encode_fraction=ratio,measured_weighted_fraction=measured['weighted_fraction'],
        measured_worst_block_fraction=measured['worst_sample_fraction'],measured_largest_raw_head=measured['largest_head_raw_bytes'],
        measured_nav_raw_max=measured['largest_nav_raw_bytes'],evidence_sha256=digest(EVIDENCE),
        scope='Engineering admission estimate. Each actual compressed block remains subject to unmodified physical volume reserve.')


def budget(job,storage,surveys,allocation_windows,logical_windows,target_windows=369,rover_views=100):
    from .r10_native_capture import available_paths,FLOOR,PRIMARY_SPARE
    roots=available_paths(job,storage)
    free={p:shutil.disk_usage(p).free for p in roots}
    room={p:n-FLOOR-(PRIMARY_SPARE if p==job.parent else 0) for p,n in free.items()}
    nav=surveys*15*storage['nav_allowance'];room[job.parent]-=nav
    head=storage['head_allowance'];base=surveys*15*head
    placed=dict(room)
    for _ in range(surveys*15):
        eligible=[p for p,n in placed.items() if n>=head]
        if not eligible:break
        p=min(eligible,key=lambda root:(root==job.parent,placed[root]));placed[p]-=head
    total_above=sum(max(0,free[p]-FLOOR-(PRIMARY_SPARE if p==job.parent else 0)) for p in roots)
    base_remainder=total_above-nav-base
    initial=allocation_windows*(1790**2*8+1_000_000)+min(allocation_windows,15)*storage['nav_allowance']+100_000_000
    recorded=json.loads(RETENTION.read_bytes())
    ratio=storage['forecast_raw_growth']*storage['forecast_encode_fraction']
    per_window=recorded['adaptive_raw_native_bytes']/recorded['adaptive_windows']*ratio
    stages=math.ceil(target_windows/logical_windows)
    detail=math.ceil(per_window*target_windows)
    coarse=stages*15*storage['nav_allowance']
    metadata=stages*25_000_000
    frame=math.ceil(recorded['wrist_largest_archive_bytes']*1.2)
    rover=rover_views*frame+384*1024**2+75_000_000+41_000_000+54_000_000
    map_export=200_000_000
    working=allocation_windows*(1790**2*8+1_000_000)
    expected_needed=detail+coarse+metadata+rover+map_export+working
    observed_base=math.ceil(recorded['base_raw_native_bytes']*storage['measured_weighted_fraction']*surveys/2)
    more=math.ceil(per_window*logical_windows)+15*storage['nav_allowance']+25_000_000
    return dict(scope='Retention planning estimates; not a coverage guarantee',
        target_windows=target_windows,comparison_rover_views=rover_views,logical_stages=stages,
        aggregate_bytes_above_reserves=total_above,estimated_retained_base_bytes=base,
        base_navigation_bytes=nav,remaining_after_forecast_base=base_remainder,
        next_allocation_allowance_bytes=initial,remaining_after_first_allocation=base_remainder-initial,
        estimated_adaptive_native_bytes=detail,maximum_stage_coarse_allowance_bytes=coarse,
        adaptive_metadata_allowance_bytes=metadata,rover_evidence_and_guard_allowance_bytes=rover,
        planning_map_and_export_metadata_bytes=map_export,next_tile_working_allowance_bytes=working,
        aggregate_future_budget_bytes=expected_needed,extra_capacity_needed_forecast=max(0,expected_needed-base_remainder),
        observed_ratio_base_bytes=observed_base,remaining_after_observed_ratio_base=total_above-nav-observed_base,
        extra_capacity_needed_observed_ratio=max(0,expected_needed-(total_above-nav-observed_base)),
        extra_per_additional_logical_stage_bytes=more,forecast_remaining_by_volume={str(p):n for p,n in placed.items()},
        minimum_primary_future_bytes=coarse+metadata+rover+map_export,
        primary_forecast_headroom=placed[job.parent],
        primary_additional_needed_forecast=max(0,coarse+metadata+rover+map_export-placed[job.parent]),
        materialized_ply_download_estimate_bytes=12*(recorded['base_rows']*surveys//2+
            round(recorded['adaptive_rows']*target_windows/recorded['adaptive_windows'])+rover_views*round(9917310/8)),
        retention_evidence_sha256=digest(RETENTION))

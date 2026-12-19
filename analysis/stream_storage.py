"""Offline read-only access to the merged product. No acquisition imports."""
import json
import os
from pathlib import Path
import sys


def merged_output(root):
    root=Path(root).resolve()
    local=root/'merged.ply'
    summary=root/'summary.json'
    index_sha=None
    if summary.is_file():
        index_sha=json.loads(summary.read_bytes()).get('merged_index_sha256')
    if not os.path.lexists(root/'.scanlab-output'):
        if index_sha is not None:
            raise ValueError('Stream summary lacks a volume binding')
        return local
    if os.path.lexists(local):
        raise ValueError('Ambiguous local and split merge')
    # Use only the trusted workspace storage resolver. Never load a run-provided path.
    parent=str(Path(__file__).resolve().parent.parent)
    if parent not in sys.path:
        sys.path.insert(0,parent)
    from rebuild import split_storage
    product=split_storage.output(root,'merged.ply')
    if not product.is_file():
        raise FileNotFoundError('Missing bound merge')
    if not summary.is_file() or index_sha!=getattr(product,'index_digest',None):
        raise ValueError('Unsealed or inconsistent merge')
    return product


def xyz_block(stream,count):
    """Both normal files and virtual readers. NumPy fromfile requires a descriptor."""
    import numpy as np
    if not 0<count<=2_000_000:
        raise ValueError('Unexpected XYZ block size')
    raw=stream.read(count*12)
    if len(raw)!=count*12:
        raise ValueError('Truncated XYZ block')
    return np.frombuffer(raw,dtype='<f4').reshape(count,3)

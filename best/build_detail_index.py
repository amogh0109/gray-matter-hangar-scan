"""Read the sealed aggregate once and build a compact spatial display index."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np

BLOCK = 65536
STRIDE = 128
BATCH = 32


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    receipt = json.loads((args.run / "aggregate-export.json").read_bytes())
    source = args.run / receipt["file"]
    total = receipt["point_count"]
    fixed = receipt["sources"][0]["points"]
    args.output.mkdir(parents=True, exist_ok=True)
    starts, counts, kinds, lower, upper = [], [], [], [], []
    dense_counts = []
    done, last_report = 0, 0
    start_time = time.monotonic()
    with source.open("rb") as stream:
        header = b""
        while not header.endswith(b"end_header\n"):
            line = stream.readline(256)
            if not line or len(header) > 1024:
                raise ValueError("Unexpected PLY header")
            header += line
        if len(header) + 12 * total != source.stat().st_size or source.stat().st_size != receipt["bytes"]:
            raise ValueError("PLY size differs from sealed receipt")
        if f"element vertex {total}\n".encode() not in header or b"binary_little_endian 1.0" not in header:
            raise ValueError("Unexpected PLY format")
        for kind, (first, length, name) in enumerate(((0, fixed, "fixed"), (fixed, total-fixed, "wrist"))):
            dense_n = 0
            with (args.output / f"{name}.dense.part").open("wb") as dense:
                for relative in range(0, length, BLOCK * BATCH):
                    amount = min(BLOCK * BATCH, length-relative)
                    rows = np.frombuffer(stream.read(amount*12), dtype="<f4").reshape(-1,3)
                    if len(rows) != amount:
                        raise ValueError("Incomplete PLY")
                    full = amount // BLOCK
                    if full:
                        groups = rows[:full*BLOCK].reshape(full,BLOCK,3)
                        lo = groups.min(axis=1)
                        hi = groups.max(axis=1)
                        lower.extend(lo)
                        upper.extend(hi)
                        starts.extend(first+relative+np.arange(full,dtype=np.int64)*BLOCK)
                        counts.extend([BLOCK]*full)
                        kinds.extend([kind]*full)
                    if full*BLOCK < amount:
                        tail = rows[full*BLOCK:]
                        starts.append(first+relative+full*BLOCK)
                        counts.append(len(tail))
                        kinds.append(kind)
                        lower.append(tail.min(axis=0))
                        upper.append(tail.max(axis=0))
                    offset = (relative//(BLOCK*BATCH)*37+kind*17) % STRIDE
                    subsample = np.ascontiguousarray(rows[offset::STRIDE])
                    dense.write(subsample.tobytes())
                    dense_n += len(subsample)
                    done += amount
                    if done-last_report >= 100_000_000:
                        print(f"Indexed {done:,}/{total:,} rows ({done/total:.1%})",flush=True)
                        last_report = done
            (args.output / f"{name}.dense.part").replace(args.output / f"{name}.dense.xyz")
            dense_counts.append(dense_n)
    lower, upper = np.asarray(lower,dtype="<f4"), np.asarray(upper,dtype="<f4")
    if not np.isfinite(lower).all() or not np.isfinite(upper).all():
        raise ValueError("Nonfinite archived spatial bounds")
    index_path = args.output / "blocks.npz"
    with (args.output / "blocks.part").open("wb") as stream:
        np.savez(stream, starts=np.asarray(starts,dtype="<i8"), counts=np.asarray(counts,dtype="<i4"),
                 kinds=np.asarray(kinds,dtype="u1"), lower=lower, upper=upper)
    (args.output / "blocks.part").replace(index_path)
    manifest = {"source":source.name,"source_sha256":receipt["sha256"],
                "source_bytes":receipt["bytes"],"total_rows":total,"header_bytes":len(header),
                "block_rows":BLOCK,"block_count":len(starts),"index_sha256":digest(index_path),
                "dense_stride":STRIDE,"dense_counts":dense_counts,
                "dense_sha256":[digest(args.output / f"{name}.dense.xyz") for name in ("fixed","wrist")],
                "elapsed_s":time.monotonic()-start_time}
    (args.output/"index-receipt.tmp").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    (args.output/"index-receipt.tmp").replace(args.output/"index-receipt.json")
    print(json.dumps(manifest),flush=True)


if __name__ == "__main__":
    main()

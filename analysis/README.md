# Offline scan evaluation

Run from the project root in PowerShell after the simulator finishes writing its files.
The local environment is already set up. To recreate it with 64-bit Python 3.11, run

```powershell
py -3.11 -m venv .venv-analysis
.\.venv-analysis\Scripts\python.exe -m pip install --only-binary=:all: -r analysis\requirements.txt
```

Run the synthetic tests and then evaluate a completed scan with

```powershell
.\.venv-analysis\Scripts\python.exe -m unittest discover -s analysis -v
.\.venv-analysis\Scripts\python.exe analysis\evaluate.py
```

The second command prints the report and writes `analysis/metrics.json`. It reads
`public/run/scan.ply` (ASCII or binary XYZ in world metres) and
`public/models/b787_10.stl`. If present, `public/run/scan.json` supplies the
transform `world = aircraftScale * STL + aircraftOffset`. Defaults are 1 and
[0, 0, 0]. Only the mesh is transformed. There is no alignment step.

Use `--cloud`, `--mesh` and `--metadata` to override paths. By default the JSON
shares the PLY basename. Use `--identity` to ignore it. For a more precise repeat,
use `--samples 5000000 --seed 42 --output analysis/large-run.json`.

## Reading the report

- **Point error** uses the shortest Euclidean distance to any object triangle
  for each observation. Distances above 100 mm are dropped. All accepted
  observations, including duplicates and errors above 3 mm, enter RMS in mm.
  RMS is null if none qualify. Thresholds apply to the coordinates stored in the PLY.
- **Coverage** estimates the percentage of total STL area within 3 mm (brief)
  and 100 mm (scorecard comparison) of any accepted observation. Both use the
  same 1,000,000 independent surface samples by default, with seed 42. Triangle
  selection is proportional to area and sampling within each triangle is uniform.
  Hidden faces count. Overlapping STL faces contribute separately.
- **Uncertainty** is a 95% Wilson interval for each coverage percentage. At one
  million samples the largest half-width is about 0.098 percentage points.
  This measures sampling variation only. It cannot account for mesh or frame
  errors or differences from the organizer's implementation. Reuse the seed
  when comparing scans of the same scene.

Keep this tool offline. It reads completed outputs and ground truth solely for
evaluation. Never feed the mesh, transform, samples or results into search,
registration or point cloud generation.

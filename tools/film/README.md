# Telescoping scan rover film

> **Historical archive.** This document records an earlier experiment. Its original runnable source and installation files are in the [pre-cleanup revision](https://github.com/amogh0109/gray-matter-hangar-scan/tree/b73748007d35f6df84e5678fe4b104267524f99c). For the current fresh R11 workflow, see the repository README and portable setup.

Play [the local page](http://127.0.0.1:5173/concept/index.html) with the existing Vite server or open [the MP4](../../public/concept/mast.mp4) directly. The scene is a choreographed mechanism study. Its coordinates and illustrative dots stay outside the simulation and evaluation.

To render again on Windows with Python 3.11, OpenGL 3.3, Segoe UI and Consolas, run from the project root. The two supplied STLs must be in public/models. The existing .venv-film already includes these packages.

```powershell
python -m venv .venv-film
.\.venv-film\Scripts\python.exe -m pip install numpy==2.4.6 moderngl==5.13.0 Pillow==13.0.0 imageio-ffmpeg==0.8.2 embreex==4.4.0.post1
.\.venv-film\Scripts\python.exe tools/film/render.py
.\.venv-film\Scripts\python.exe tools/film/verify.py
```

Use `render.py --preview` for selected reduced frames. A full render streams RGB to FFmpeg and replaces the MP4 on success. Verification decodes the entire movie, extracts the poster and makes a review sheet. The aircraft bounding check is specific to the staged route. Change it if the choreography or dimensions change.

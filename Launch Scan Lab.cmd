@echo off
setlocal
cd /d "%~dp0"
set "PY=.venv-rebuild\Scripts\python.exe"
set "DEMO=.rebuild-runs\dd19254eb74e2d17ecd830d5"
if exist ".rebuild-runs\9df44b140669ff42fb2dad1a\summary.json" set "DEMO=.rebuild-runs\9df44b140669ff42fb2dad1a"
if exist ".rebuild-runs\155f69121819805c84df91cf\summary.json" set "DEMO=.rebuild-runs\155f69121819805c84df91cf"
if exist ".rebuild-runs\949c5de52cf0bf7d56d33eff\summary.json" set "DEMO=.rebuild-runs\949c5de52cf0bf7d56d33eff"
if exist ".rebuild-runs\13c1b0b6cf0a5acbd2b1af28\summary.json" set "DEMO=.rebuild-runs\13c1b0b6cf0a5acbd2b1af28"
if exist ".rebuild-runs\b0b37e0792ee102fba309f8f\summary.json" set "DEMO=.rebuild-runs\b0b37e0792ee102fba309f8f"
set "PYTHONDONTWRITEBYTECODE=1"
set "GRAYMATTER_CUDA_BUFFERS=2"
set "PYGAME_HIDE_SUPPORT_PROMPT=1"
set "OPENBLAS_NUM_THREADS=1"
if not exist "%PY%" (
  echo Set up Python 3.11 following rebuild\README.md first.
  pause
  exit /b 1
)
if exist "%DEMO%\summary.json" (
  "%PY%" -m rebuild.app --layout trial-p40-gst --replay "%DEMO%" %*
) else (
  "%PY%" -m rebuild.app --layout trial-p40-gst %*
)
if errorlevel 1 pause

@echo off
setlocal
cd /d "%~dp0"
set "PY=.venv-rebuild\Scripts\python.exe"
if not exist "%PY%" (
  echo Missing local desktop Python environment. See research\industrial\release08\integration.md.
  pause
  exit /b 1
)
if "%~1"=="" (
  "%PY%" -B -u -m rebuild.r08_manual --launch
) else (
  "%PY%" -B -u -m rebuild.r08_manual %*
)
if errorlevel 1 (
  if "%~1"=="" pause
  exit /b 1
)

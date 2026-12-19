@echo off
setlocal
cd /d "%~dp0"
for /f %%i in ('powershell.exe -NoProfile -Command "Get-Date -Format yyyyMMdd-HHmmss"') do set "R15_TAG=%%i"
set "R15_ROOT=E:\GrayMatter-runs"
set "R15_JOB=%R15_ROOT%\r15-manual-%R15_TAG%"
set "R15_PRIOR=%R15_ROOT%\r15-rover-short-20261218"
set "R15_SUPPORT=%R15_ROOT%\r15-sensor-host01\merged-support.npz"
set "R15_RECEIPT=%R15_ROOT%\r15-sensor-host01\support.json"
if not exist "%R15_PRIOR%\continuation-assessment.json" (
  echo R15 short validation must finish and seal its independent receipt first.
  exit /b 1
)
if /i "%~1"=="--check" goto Check
.venv-rebuild\Scripts\python.exe -B -u -m rebuild.r15_runner --fixed "%R15_ROOT%\r11-da6d226372705d7a381b" --reference-index "%R15_ROOT%\r12-registration-forensic01\reference.npy" --source public\models\b787_10.stl --job "%R15_JOB%" --prior-continuation "%R15_ROOT%\r12-continuation-20261218-151524" --prior-continuation "%R15_ROOT%\r13-restart-20261218-1623" --prior-continuation "%R15_ROOT%\r14-footprint-short-20261218" --prior-continuation "%R15_PRIOR%" --support "%R15_SUPPORT%" --support-receipt "%R15_RECEIPT%" --manual
if errorlevel 1 goto Hold
.venv-rebuild\Scripts\python.exe -B -u -m analysis.r15_next_audit "%R15_JOB%" "%R15_PRIOR%" public\models\b787_10.stl
if errorlevel 1 goto Hold
echo Sealed run: %R15_JOB%
echo Local replay: .venv-rebuild\Scripts\python.exe -B -m rebuild.r15_replay "%R15_JOB%" --port 5212
pause
exit /b 0
:Check
.venv-rebuild\Scripts\python.exe -B -u -m rebuild.r15_runner --fixed "%R15_ROOT%\r11-da6d226372705d7a381b" --reference-index "%R15_ROOT%\r12-registration-forensic01\reference.npy" --source public\models\b787_10.stl --job "%R15_JOB%" --prior-continuation "%R15_ROOT%\r12-continuation-20261218-151524" --prior-continuation "%R15_ROOT%\r13-restart-20261218-1623" --prior-continuation "%R15_ROOT%\r14-footprint-short-20261218" --prior-continuation "%R15_PRIOR%" --support "%R15_SUPPORT%" --support-receipt "%R15_RECEIPT%"
exit /b %ERRORLEVEL%
:Hold
echo Mission or independent assessment stopped. Review %R15_JOB% and its progress.
pause
exit /b 1

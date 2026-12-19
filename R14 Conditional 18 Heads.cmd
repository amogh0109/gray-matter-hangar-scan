@echo off
cd /d "%~dp0"
.venv-rebuild\Scripts\python.exe -B -m rebuild.r14_18_runner --source public\models\b787_10.stl --output-volume E:\GrayMatter-runs --surveys 2 --scenario nominal %*
pause

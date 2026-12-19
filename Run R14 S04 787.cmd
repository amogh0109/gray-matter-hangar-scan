@echo off
cd /d "%~dp0"
.venv-rebuild\Scripts\python.exe -B -m rebuild.r14_manual --source public\models\b787_10.stl --output-volume E:\GrayMatter-runs --layout s04 --scenario nominal --evaluate %*
pause

@echo off
setlocal
cd /d "%~dp0"
".venv-rebuild\Scripts\python.exe" -B -u -m rebuild.r12_manual %*

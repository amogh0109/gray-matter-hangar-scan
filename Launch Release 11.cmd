@echo off
setlocal
cd /d "%~dp0"
".venv-rebuild\Scripts\python.exe" -B -u -m rebuild.r11_manual %*
if errorlevel 1 if "%~1"=="" pause

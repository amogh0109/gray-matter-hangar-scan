@echo off
setlocal
cd /d "%~dp0"
call "Launch Release 12.cmd" --source "E:\GrayMatter-runs\r11-da6d226372705d7a381b.stl" --output-volume "E:\GrayMatter-runs" --staged "E:\GrayMatter-runs\r11-da6d226372705d7a381b" --reference-index "E:\GrayMatter-runs\r12-registration-forensic01\reference.npy" --continue-robot %*
exit /b %errorlevel%

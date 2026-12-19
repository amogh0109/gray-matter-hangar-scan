@echo off
setlocal
cd /d "%~dp0"
call "Launch Release 11.cmd" --source "%~dp0public\models\b787_10.stl" --layout s04 --scenario nominal --surveys 2 --logical-windows 96 --anchors 4096 --windows 4 --evaluate %*
exit /b %errorlevel%

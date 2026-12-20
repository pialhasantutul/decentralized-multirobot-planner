@echo off
REM Double-click to start the robot brain bridge (keep this window open)
cd /d "%~dp0"
python tools\robot_bridge.py
pause

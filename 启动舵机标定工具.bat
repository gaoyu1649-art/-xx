@echo off
cd /d "%~dp0"
python "%~dp0tools\servo_monitor.py"
if errorlevel 1 pause

@echo off
cd /d "%~dp0.."
set PYTHONDONTWRITEBYTECODE=1
".runtime\dashboard\Scripts\python.exe" tools\test_imu.py
pause

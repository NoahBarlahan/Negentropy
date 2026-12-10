@echo off
cd /d "%~dp0"
set PYTHONDONTWRITEBYTECODE=1
".runtime\dashboard\Scripts\python.exe" tools\zero_servos.py
if errorlevel 1 pause

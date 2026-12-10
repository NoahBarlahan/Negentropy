@echo off
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Create the Python environment using README.md first.
  pause
  exit /b 1
)
".venv\Scripts\python.exe" dashboard\app.py

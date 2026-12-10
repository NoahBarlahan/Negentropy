@echo off
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" dashboard\app.py
) else if exist "..\.venv\Scripts\python.exe" (
  "..\.venv\Scripts\python.exe" dashboard\app.py
) else (
  echo Create the Python environment using README.md first.
  pause
  exit /b 1
)

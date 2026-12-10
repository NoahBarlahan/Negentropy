@echo off
cd /d "%~dp0"
set PYTHONDONTWRITEBYTECODE=1
if not exist ".runtime\dashboard\Scripts\python.exe" (
  echo See docs\START_HERE.txt to recreate the dashboard environment.
  pause
  exit /b 1
)
".runtime\dashboard\Scripts\python.exe" -m streamlit run dashboard\app.py --server.address 127.0.0.1 --server.port 8502 --server.headless true --browser.gatherUsageStats false
if errorlevel 1 pause

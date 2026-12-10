@echo off
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" tools\biped_bench\app.py
) else if exist "..\.runtime\dashboard\Scripts\python.exe" (
    "..\.runtime\dashboard\Scripts\python.exe" tools\biped_bench\app.py
) else (
    py -3 tools\biped_bench\app.py
)
if errorlevel 1 pause

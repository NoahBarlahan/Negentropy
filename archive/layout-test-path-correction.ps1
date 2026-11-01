$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath('C:\Users\noah\Desktop\Personal Engineering\Code Projects\Negentropy')
$stage='C:\Users\noah\Desktop\HITL-DT\robot_setup_stage'
$stamp=Get-Date -Format 'yyyyMMdd-HHmmss'
$manifest='archive/layout move manifest plus tests relocation correction'
$source=[IO.Path]::GetFullPath((Join-Path $root 'archive\old_python\tests\dashboard'))
$destination=[IO.Path]::GetFullPath((Join-Path $root 'tests\dashboard'))
if(-not $source.StartsWith($root+'\') -or -not $destination.StartsWith($root+'\')){throw 'Invalid move scope'}
if(Test-Path -LiteralPath $destination){throw 'Tests destination already exists'}
Move-Item -LiteralPath $source -Destination $destination
$conftest=Join-Path $root 'tests\dashboard\conftest.py'
$text=Get-Content -Raw -LiteralPath $conftest
$text=$text.Replace('Path(__file__).resolve().parents[1]','(Path(__file__).resolve().parents[2]/''dashboard'')')
Set-Content -LiteralPath $conftest -Value $text -Encoding utf8
$ui=Join-Path $root 'tests\dashboard\test_ui.py'
$text=Get-Content -Raw -LiteralPath $ui
$text=$text.Replace("Path(__file__).resolve().parents[1]/'app.py'","Path(__file__).resolve().parents[2]/'dashboard'/'design_app.py'")
Set-Content -LiteralPath $ui -Value $text -Encoding utf8
$run=@'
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
'@
Set-Content -LiteralPath (Join-Path $root 'run_dashboard.bat') -Value $run -Encoding ascii
$zero=@'
@echo off
cd /d "%~dp0"
set PYTHONDONTWRITEBYTECODE=1
".runtime\dashboard\Scripts\python.exe" tools\zero_servos.py
if errorlevel 1 pause
'@
Set-Content -LiteralPath (Join-Path $root 'zero_servos.bat') -Value $zero -Encoding ascii
$imu=@'
@echo off
cd /d "%~dp0.."
set PYTHONDONTWRITEBYTECODE=1
".runtime\dashboard\Scripts\python.exe" tools\test_imu.py
pause
'@
Set-Content -LiteralPath (Join-Path $root 'tools\test_imu.bat') -Value $imu -Encoding ascii
Add-Content -LiteralPath (Join-Path $root '.gitignore') -Value "`n# Organized local runtime and robot measurements`n.runtime/`ndata/`narchive/runtime_cache/`narchive/old_python/.balance-build/"
Copy-Item -LiteralPath (Join-Path $stage 'reorganize.ps1') -Destination (Join-Path $root ('archive\layout-'+$stamp+'.ps1'))
Write-Output 'Reorganized. Root launchers: run_dashboard.bat and zero_servos.bat.'
Write-Output "Move manifest: $manifest"

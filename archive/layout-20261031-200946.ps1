$ErrorActionPreference='Stop'
$root=[IO.Path]::GetFullPath('C:\Users\noah\Desktop\Personal Engineering\Code Projects\Negentropy')
$stage='C:\Users\noah\Desktop\HITL-DT\robot_setup_stage'
function Inside([string]$path){
  $full=[IO.Path]::GetFullPath($path)
  if(-not $full.StartsWith($root+'\',[StringComparison]::OrdinalIgnoreCase)){throw "Outside project: $full"}
  return $full
}
$modules=@('cad_export.py','config.py','design_goals.py','gait.py','model.py','plots.py','suggestions.py','sweep.py','units.py')
$docs=@('BALANCING.md','BIPED_DASHBOARD.md','SOURCES_AND_MODEL.md','VALIDATION.md','WALKING_PREVIEW.md')
$oldArduino=@('BalanceMega','WheelTestMega','InitialStepperMotor')
$plan=@()
foreach($item in Get-ChildItem -Force -LiteralPath $root){
  $name=$item.Name
  if($name -in @('.git','.gitignore','.history','archive','run_dashboard.bat')){continue}
  $relative=switch($name){
    'app.py' {'dashboard\design_app.py'}
    '.dashboard-venv' {'.runtime\dashboard'}
    '.venv' {'.runtime\legacy\camera-venv'}
    '.balance-venv' {'.runtime\legacy\balance-venv'}
    'dashboard_tests' {'tests\dashboard'}
    'tests' {'archive\old_python\tests'}
    'dashboard-requirements.txt' {'dashboard\requirements.txt'}
    'dashboard-requirements-tested.txt' {'dashboard\requirements-tested.txt'}
    'README.md' {'docs\PROJECT_HISTORY.md'}
    'cad_handoff' {'cad\handoff'}
    'example_config.json' {'dashboard\example_config.json'}
    'Electronics' {'hardware\Electronics'}
    '__pycache__' {'archive\runtime_cache\root-cache'}
    default {
      if($name -in $modules){'dashboard\'+$name}
      elseif($name -in $docs){'docs\'+$name}
      elseif($name -in $oldArduino -or $item.Extension -eq '.ino'){'archive\old_arduino\'+$name}
      elseif($item.Extension -eq '.png' -or $item.Extension -eq '.html'){'docs\previews\'+$name}
      elseif($item.Extension -eq '.txt' -and $name -like '*HipSpacing*'){'cad\manual\'+$name}
      else {'archive\old_python\'+$name}
    }
  }
  $plan+=[pscustomobject]@{Source=(Inside $item.FullName);Destination=(Inside (Join-Path $root $relative))}
}
# Reclassify existing archives without moving the archive directory into itself.
foreach($item in Get-ChildItem -Force -LiteralPath (Join-Path $root 'archive')){
  if($item.Name -in @('old_arduino','old_python','dashboard_versions','previous_experiments','runtime_cache')){continue}
  $group=if($item.Name -like '*dashboard*' -or $item.Extension -eq '.zip'){'dashboard_versions'}else{'previous_experiments'}
  $plan+=[pscustomobject]@{Source=(Inside $item.FullName);Destination=(Inside (Join-Path $root ('archive\'+$group+'\'+$item.Name)))}
}
foreach($move in $plan){if(Test-Path -LiteralPath $move.Destination){throw "Destination exists; no move performed: $($move.Destination)"}}
if(Test-Path -LiteralPath (Join-Path $root 'dashboard\app.py')){throw 'New layout already exists; stop rather than overwrite.'}
$stamp=Get-Date -Format 'yyyyMMdd-HHmmss'
$manifest=Join-Path $root ('archive\layout-'+$stamp+'.csv')
$plan | Export-Csv -LiteralPath $manifest -NoTypeInformation
Copy-Item -LiteralPath (Join-Path $root 'run_dashboard.bat') -Destination (Join-Path $root ('archive\launcher-before-'+$stamp+'.bat'))
foreach($move in $plan){
  New-Item -Path (Split-Path -Parent $move.Destination) -ItemType Directory -Force | Out-Null
  Move-Item -LiteralPath $move.Source -Destination $move.Destination
}
foreach($folder in @('tools','firmware\bench_tools','data','tests\bench','docs')){
  New-Item -Path (Join-Path $root $folder) -ItemType Directory -Force | Out-Null
}
foreach($file in @('app.py','robot_store.py','bench_link.py','bench_dashboard.py')){
  Copy-Item -LiteralPath (Join-Path $stage $file) -Destination (Join-Path $root 'dashboard')
}
Copy-Item -LiteralPath (Join-Path $stage 'zero_servos.py'),(Join-Path $stage 'test_imu.py') -Destination (Join-Path $root 'tools')
Copy-Item -LiteralPath (Join-Path $stage 'bench_tools.ino') -Destination (Join-Path $root 'firmware\bench_tools\bench_tools.ino')
Copy-Item -LiteralPath (Join-Path $stage 'START_HERE.txt'),(Join-Path $stage 'ROBOT_QUESTIONS.txt') -Destination (Join-Path $root 'docs')
Copy-Item -LiteralPath (Join-Path $stage 'test_bench.py') -Destination (Join-Path $root 'tests\bench')
$requirements=Join-Path $root 'dashboard\requirements.txt'
Add-Content -LiteralPath $requirements -Value "`npyserial==3.5`npandas>=2.2,<4"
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

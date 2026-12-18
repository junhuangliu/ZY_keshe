@echo off
setlocal

set "PY=C:\Users\JunHuangliu\AppData\Local\Python\pythoncore-3.14-64\python.exe"
set "SCRIPT=%~dp0view_v5_arm.py"

if not exist "%PY%" (
  echo [ERROR] Python not found: %PY%
  pause
  exit /b 1
)
if not exist "%SCRIPT%" (
  echo [ERROR] Script not found: %SCRIPT%
  pause
  exit /b 1
)

echo Starting MuJoCo arm simulation...
start "" "%PY%" "%SCRIPT%"
endlocal
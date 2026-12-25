@echo off
setlocal
cd /d "%~dp0.." || exit /b 1
set "PYTHONPATH=%CD%\ros2_ws\src\padlock"
set "PYTHON=%LOCALAPPDATA%\PadLock\venv\Scripts\python.exe"
if not "%~1"=="" set "PYTHON=%~1"
if not exist "%PYTHON%" (
  echo Pass the path to a Python interpreter with requirements-dev.txt installed.
  exit /b 1
)
"%PYTHON%" -m pytest -q || exit /b 1
"%PYTHON%" -m padlock.offline
exit /b %ERRORLEVEL%

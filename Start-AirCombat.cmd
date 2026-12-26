@echo off
setlocal
set "PYTHONUTF8=1"
set "OPEN3D_DISABLE_WEB_VISUALIZER=true"
set "AIRCOMBAT_PY=python"
if exist "%~dp0.venv\Scripts\python.exe" set "AIRCOMBAT_PY=%~dp0.venv\Scripts\python.exe"
"%AIRCOMBAT_PY%" -B "%~dp0main.py" %*
set "rc=%ERRORLEVEL%"
if not "%rc%"=="0" if "%~1"=="" pause
exit /b %rc%

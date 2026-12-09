@echo off
setlocal
set "viewerEnv=%USERPROFILE%\.venvs\qgc-model"
if not exist "%viewerEnv%\Scripts\python.exe" (
    python -m venv "%viewerEnv%" || goto :failed
)
"%viewerEnv%\Scripts\python.exe" -c "import PySide6.QtQuick3D, pymavlink, pyulog, rosbags.rosbag1" >nul 2>&1
if errorlevel 1 (
    "%viewerEnv%\Scripts\python.exe" -m pip install -r "%~dp0requirements.txt" || goto :failed
)
"%viewerEnv%\Scripts\python.exe" -B "%~dp0viewer.py" %*
if not errorlevel 1 exit /b 0
:failed
pause
exit /b 1

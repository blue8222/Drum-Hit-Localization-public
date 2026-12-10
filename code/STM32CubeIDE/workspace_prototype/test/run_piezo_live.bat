@echo off
setlocal
set "PYDIR=C:\Users\Administrator\STM32CubeIDE\workspace_1.19.0\test"
set "SCRIPT=%~dp0piezo_live.py"
if not exist "%SCRIPT%" set "SCRIPT=%PYDIR%\piezo_live.py"
if not exist "%SCRIPT%" (
  echo Could not find piezo_live.py.
  echo Expected next to this .bat, or at: %PYDIR%\piezo_live.py
  echo Press any key to close...
  pause >nul
  exit /b 1
)

set "PY=python"
where python >nul 2>nul
if errorlevel 1 set "PY=C:\Users\dager\AppData\Local\Programs\Python\Python310\python.exe"

"%PY%" "%SCRIPT%" %*
if errorlevel 1 (
  echo.
  echo piezo_live.py exited with an error ^(code %errorlevel%^).
  echo Press any key to close...
  pause >nul
)
endlocal

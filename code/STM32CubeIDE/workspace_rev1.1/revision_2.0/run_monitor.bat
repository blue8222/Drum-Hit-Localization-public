@echo off
setlocal
cd /d "%~dp0"

set "PY=python"
where python >nul 2>nul || set "PY=py"

%PY% -c "import sys" >nul 2>nul
if errorlevel 1 (
    echo Python 3 was not found on PATH.
    pause
    exit /b 1
)

%PY% -c "import serial, matplotlib" >nul 2>nul
if errorlevel 1 (
    echo Installing Python requirements...
    %PY% -m pip install -r "%~dp0host\requirements.txt"
    if errorlevel 1 (
        echo.
        echo Could not install the required packages.
        pause
        exit /b 1
    )
)

%PY% "%~dp0host\drum_monitor.py" %*
if errorlevel 1 (
    echo.
    echo The monitor exited with an error.
    pause
)
exit /b 0

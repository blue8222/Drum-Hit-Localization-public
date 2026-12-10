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

%PY% -c "import serial, numpy" >nul 2>nul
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

if not exist "%~dp0calibrate.ini" (
    echo calibrate.ini was not found next to this script.
    pause
    exit /b 1
)

rem Settings come from calibrate.ini; extra arguments override for one run,
rem e.g.  run_calibration.bat --hits 10
rem
rem A .bat run always ends with the apply/abort prompt, so force --confirm
rem unless the operator already asked for --confirm or --yes.
set "CONFIRM_ARG=--confirm"
echo(%*| findstr /I /C:"--confirm" /C:"--yes" >nul 2>nul
if not errorlevel 1 set "CONFIRM_ARG="

rem Choose the 0-exit wording from the resolved command.  Only say "applied"
rem when --apply (files) or --apply-live/--push-only was actually requested;
rem --dry-run and --print-command never touch the board.
set "APPLY_MESSAGE=No changes were requested."
echo(%*| findstr /I /C:"--dry-run" /C:"--print-command" >nul 2>nul
if not errorlevel 1 goto :apply_message_ready
%PY% "%~dp0host\run_calibration.py" --ini "%~dp0calibrate.ini" --print-command %* 2>nul | findstr /C:"--apply" /C:"--push-only" >nul 2>nul
if not errorlevel 1 set "APPLY_MESSAGE=Calibration applied."
:apply_message_ready

%PY% "%~dp0host\run_calibration.py" --ini "%~dp0calibrate.ini" %CONFIRM_ARG% %*
set "RC=%ERRORLEVEL%"

if "%RC%"=="0" goto :calib_ok
if "%RC%"=="3" goto :calib_abort
goto :calib_fail

:calib_ok
echo.
echo %APPLY_MESSAGE%
pause
exit /b 0

:calib_abort
echo.
echo Aborted. The board was not changed.
pause
exit /b 0

:calib_fail
echo.
echo Calibration failed.
echo See the message above for details.
pause
exit /b 1

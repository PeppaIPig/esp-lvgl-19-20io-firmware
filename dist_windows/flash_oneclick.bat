@echo off
setlocal EnableExtensions
rem ==============================================================================
rem ESP32-S3 Firmware One-Click Flash Tool
rem ==============================================================================
cd /d "%~dp0"
title ESP32-S3 Firmware One-Click Flash Tool

set "PYTHON_CMD="
set "CAND="
set "RUN_RET=1"

rem ---- 1. python in PATH -------------------------------------------------------
where python >nul 2>&1
if errorlevel 1 goto try_py
set "CAND=python"
call :probe
if defined PYTHON_CMD goto have_python

:try_py
where py >nul 2>&1
if errorlevel 1 goto try_python3
set "CAND=py -3"
call :probe
if defined PYTHON_CMD goto have_python

:try_python3
where python3 >nul 2>&1
if errorlevel 1 goto try_localappdata
set "CAND=python3"
call :probe
if defined PYTHON_CMD goto have_python

:try_localappdata
for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*") do call :probe_file "%%D\python.exe"
if defined PYTHON_CMD goto have_python

:try_cpython
for /d %%D in ("C:\Python3*") do call :probe_file "%%D\python.exe"
if defined PYTHON_CMD goto have_python

goto no_python

:probe
%CAND% -c "import sys" >nul 2>&1
if errorlevel 1 goto :eof
set "PYTHON_CMD=%CAND%"
goto :eof

:probe_file
if not exist "%~1" goto :eof
set "CAND="%~1""
call :probe
goto :eof

:have_python
echo [OK] Using Python: %PYTHON_CMD%
echo.

set "SCRIPT_FILE="
if exist "%~dp0flash_auto.py" set "SCRIPT_FILE=%~dp0flash_auto.py"
if "%SCRIPT_FILE%"=="" (
    for /r "%~dp0" %%F in (flash_auto.py) do if exist "%%F" set "SCRIPT_FILE=%%F"
)

if "%SCRIPT_FILE%"=="" (
    echo [ERROR] flash_auto.py was not found!
    echo Current directory: %~dp0
    echo.
    pause
    exit /b 1
)

%PYTHON_CMD% "%SCRIPT_FILE%" %*
set "RUN_RET=%errorlevel%"
echo.
if "%RUN_RET%"=="0" goto run_ok
echo [NOTE] Finished with code %RUN_RET%.
goto run_end

:run_ok
echo [SUCCESS] Operation completed!

:run_end
echo.
pause
exit /b %RUN_RET%

:no_python
echo ==============================================================================
echo [ERROR] Python 3 was not detected on your computer!
echo ==============================================================================
echo.
echo Please install Python 3 from the official site:
echo   https://www.python.org/downloads/
echo.
echo IMPORTANT: check "Add python.exe to PATH" during installation.
echo.
pause
exit /b 1

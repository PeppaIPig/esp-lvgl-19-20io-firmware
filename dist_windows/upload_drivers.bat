@echo off
setlocal EnableExtensions
rem ==============================================================================
rem ESP32-S3 Drivers Upload & Sync Tool (Windows)
rem ==============================================================================
cd /d "%~dp0"
title ESP32-S3 Drivers Upload Tool

set "PYTHON_CMD="
set "CAND="
set "UPLOAD_RET=1"

rem ---- 1. python in PATH -------------------------------------------------------
where python >nul 2>&1
if errorlevel 1 goto try_py
set "CAND=python"
call :probe
if defined PYTHON_CMD goto have_python

:try_py
rem ---- 2. py launcher ---------------------------------------------------------
where py >nul 2>&1
if errorlevel 1 goto try_python3
set "CAND=py -3"
call :probe
if defined PYTHON_CMD goto have_python

:try_python3
rem ---- 3. python3 -------------------------------------------------------------
where python3 >nul 2>&1
if errorlevel 1 goto try_localappdata
set "CAND=python3"
call :probe
if defined PYTHON_CMD goto have_python

:try_localappdata
rem ---- 4. %LOCALAPPDATA%\Programs\Python\Python3* -----------------------------
for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*") do call :probe_file "%%D\python.exe"
if defined PYTHON_CMD goto have_python

:try_cpython
rem ---- 5. C:\Python3* ---------------------------------------------------------
for /d %%D in ("C:\Python3*") do call :probe_file "%%D\python.exe"
if defined PYTHON_CMD goto have_python

rem ---- Python not found -------------------------------------------------------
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
%PYTHON_CMD% "%~dp0upload_drivers.py" %*
set "UPLOAD_RET=%errorlevel%"
echo.
if "%UPLOAD_RET%"=="0" goto upload_ok
echo [NOTE] Upload finished with code %UPLOAD_RET%.
goto upload_end

:upload_ok
echo [SUCCESS] Drivers upload completed!

:upload_end
echo.
pause
exit /b %UPLOAD_RET%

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

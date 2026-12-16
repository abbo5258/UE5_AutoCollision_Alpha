@echo off
setlocal EnableExtensions
cd /d "%~dp0"

echo ==================================================
echo UE5 Auto Collision Generator - Environment Setup
echo ==================================================
echo.

set "BASE_PY="

rem Prefer a working 64-bit Python already on PATH.
where python >nul 2>nul
if not errorlevel 1 (
    for /f "delims=" %%P in ('python -c "import sys; print(sys.executable)" 2^>nul') do set "BASE_PY=%%P"
)

rem Fall back to the Windows Python Launcher.
if not defined BASE_PY (
    where py >nul 2>nul
    if not errorlevel 1 (
        for /f "delims=" %%P in ('py -3 -c "import sys; print(sys.executable)" 2^>nul') do set "BASE_PY=%%P"
    )
)

if not defined BASE_PY (
    echo [ERROR] No 64-bit Python 3.9 or newer was found.
    echo Install Python 3.11 or newer x64, then run this file again.
    pause
    exit /b 1
)

echo [INFO] Base Python: %BASE_PY%
"%BASE_PY%" --version
if errorlevel 1 goto :failed
"%BASE_PY%" -c "import sys,struct; raise SystemExit(0 if sys.version_info >= (3,9) and struct.calcsize('P') == 8 else 1)"
if errorlevel 1 (echo [ERROR] Python 3.9+ 64-bit is required.& goto :failed)

if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" -c "import sys; print(sys.executable)" >nul 2>nul
    if errorlevel 1 (
        echo [INFO] Existing .venv is invalid; rebuilding it.
        rmdir /s /q ".venv"
    )
)

if not exist ".venv\Scripts\python.exe" (
    echo [INFO] Creating plugin-local virtual environment...
    "%BASE_PY%" -m venv ".venv"
    if errorlevel 1 goto :failed
)

echo [INFO] Installing runtime packages into .venv...
".venv\Scripts\python.exe" -m pip install --upgrade pip
if errorlevel 1 goto :failed
".venv\Scripts\python.exe" -m pip install "coacd==1.0.14" numpy
if errorlevel 1 goto :failed

call :verify
if errorlevel 1 goto :failed
echo.
echo [SUCCESS] CoACD and UBX Python environment is ready.
echo Python path: %~dp0.venv\Scripts\python.exe
echo Open 3ds Max and run the launcher file in this folder.
pause
exit /b 0

:verify
".venv\Scripts\python.exe" -c "import sys,coacd,numpy; print('Python:',sys.version.split()[0]); print('Interpreter:',sys.executable); print('CoACD:',getattr(coacd,'__version__','installed')); print('NumPy:',numpy.__version__); print('run_coacd:',callable(coacd.run_coacd)); print('CoACD Mesh:',callable(coacd.Mesh))"
if errorlevel 1 exit /b 1
exit /b 0

:failed
echo.
echo [ERROR] Environment installation or verification failed.
echo Keep this window open and send a screenshot of the error.
pause
exit /b 1

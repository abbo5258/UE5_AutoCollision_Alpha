@echo off
setlocal EnableExtensions
cd /d "%~dp0"
echo ==================================================
echo UE5 Auto Collision - Repair Dependencies
echo ==================================================
echo.
if not exist ".venv\Scripts\python.exe" (
    echo [ERROR] Plugin .venv not found. Run Install_CoACD_Environment.bat first.
    pause
    exit /b 1
)
".venv\Scripts\python.exe" -m pip install --upgrade pip
if errorlevel 1 goto :failed
".venv\Scripts\python.exe" -m pip install "coacd==1.0.14" numpy
if errorlevel 1 goto :failed
".venv\Scripts\python.exe" -c "import coacd,numpy; print('CoACD:',getattr(coacd,'__version__','installed')); print('NumPy:',numpy.__version__); print('run_coacd:',callable(coacd.run_coacd))"
if errorlevel 1 goto :failed
echo.
echo [SUCCESS] Dependencies repaired.
pause
exit /b 0
:failed
echo.
echo [ERROR] Repair failed. Send this window screenshot.
pause
exit /b 1

@echo off
setlocal EnableExtensions
cd /d "%~dp0"
echo ==================================================
echo UE5 Auto Collision Alpha - repair OBJ encoding dependency
echo ==================================================
echo.
set "VENV_PY=%~dp0.venv\Scripts\python.exe"
if not exist "%VENV_PY%" (
  echo [ERROR] Plugin virtual environment not found.
  echo Run Install_CoACD_Environment.bat first.
  pause
  exit /b 1
)
echo [INFO] Installing charset-normalizer into the plugin-local environment...
"%VENV_PY%" -m pip install --upgrade charset-normalizer
if errorlevel 1 goto :failed

echo.
echo [INFO] Verifying Trimesh encoding fallback...
"%VENV_PY%" -c "import charset_normalizer,trimesh; print('charset-normalizer:',charset_normalizer.__version__); print('trimesh:',trimesh.__version__); print('Dependency check: OK')"
if errorlevel 1 goto :failed

echo.
echo [SUCCESS] OBJ encoding dependency repaired.
echo Reopen 3ds Max and retry UCX generation.
pause
exit /b 0
:failed
echo.
echo [ERROR] Repair failed. Please send the full console output.
pause
exit /b 1

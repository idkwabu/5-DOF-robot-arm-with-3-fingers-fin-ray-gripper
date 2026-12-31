@echo off
setlocal
cd /d "%~dp0"

echo =============================================
echo DUM-E project setup
echo =============================================

where py >nul 2>nul
if errorlevel 1 (
    echo ERROR: Python launcher "py" was not found.
    echo Install Python 3.13 and make sure the Python launcher is available on PATH.
    pause
    exit /b 1
)

echo Creating Python virtual environment...
py -3.13 -m venv .venv
if errorlevel 1 (
    echo ERROR: Could not create .venv. Confirm Python 3.13 is installed.
    pause
    exit /b 1
)

echo Updating pip...
call .venv\Scripts\python.exe -m pip install --upgrade pip
if errorlevel 1 goto :install_failed

echo Installing project Python dependencies...
call .venv\Scripts\python.exe -m pip install ollama matplotlib numpy opencv-python mediapipe pyserial
if errorlevel 1 goto :install_failed

echo.
echo Checking Ollama and downloading the project model when available...
where ollama >nul 2>nul
if errorlevel 1 (
    echo Ollama was not found. Install Ollama separately from https://ollama.com/download
    echo Then run: ollama pull qwen3:8b
) else (
    ollama pull qwen3:8b
    if errorlevel 1 echo WARNING: Model download failed. Run "ollama pull qwen3:8b" later.
)

echo.
echo Please install MATLAB/SIMULINK/SIMSCAPE manually.
echo.
echo Setup finished. Start the main application with:
echo .venv\Scripts\python.exe Dum-E.py
echo.
pause
exit /b 0

:install_failed
echo ERROR: Python dependency installation failed.
pause
exit /b 1

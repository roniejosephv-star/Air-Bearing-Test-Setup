# Staride SO-101 Testbed — Windows PowerShell Bootstrap Script
$ErrorActionPreference = "Stop"

Write-Host "=== Staride SO-101 Testbed: Windows Environment Setup ===" -ForegroundColor Cyan

# 1. Check Python
$pythonCmd = Get-Command python -ErrorAction SilentlyContinue
if (-not $pythonCmd) {
    Write-Error "Python 3.10+ not found in PATH. Please install Python 3.11+ and retry."
    exit 1
}
python --version

# 2. Create virtual environment if missing
if (-not (Test-Path ".venv")) {
    Write-Host "Creating Python virtual environment (.venv)..." -ForegroundColor Yellow
    python -m venv .venv
}

$venvPython = ".\.venv\Scripts\python.exe"
$venvPip = ".\.venv\Scripts\pip.exe"

# 3. Upgrade pip & install dependencies
Write-Host "Installing dependencies from requirements.txt..." -ForegroundColor Yellow
& $venvPython -m pip install --upgrade pip --quiet
& $venvPip install -r requirements.txt

# 4. Verify MuJoCo installation
Write-Host "Verifying MuJoCo import..." -ForegroundColor Yellow
& $venvPython -c "import mujoco, numpy, pandas; print('MuJoCo version:', mujoco.__version__)"

# 5. Run baseline FAT verification
Write-Host "Running baseline FAT verification harness..." -ForegroundColor Yellow
& $venvPython simun_fat_verification.py

Write-Host "`n=== Stage 0 Bootstrap Complete! ===" -ForegroundColor Green

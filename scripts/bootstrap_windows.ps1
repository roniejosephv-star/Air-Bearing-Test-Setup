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
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

# 2. Create virtual environment if missing
if (-not (Test-Path ".venv")) {
    Write-Host "Creating Python virtual environment (.venv)..." -ForegroundColor Yellow
    python -m venv .venv
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

$venvPython = ".\.venv\Scripts\python.exe"
$venvPip = ".\.venv\Scripts\pip.exe"

# 3. Upgrade pip & install dependencies
Write-Host "Installing dependencies from requirements.txt..." -ForegroundColor Yellow
& $venvPython -m pip install --upgrade pip --quiet
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $venvPip install -r requirements.txt
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

# 4. Verify core scientific & MuJoCo imports
Write-Host "Verifying MuJoCo and scientific stack imports..." -ForegroundColor Yellow
& $venvPython -c "import mujoco, numpy, scipy, pandas, cv2; print('MuJoCo:', mujoco.__version__, '| NumPy:', numpy.__version__, '| SciPy:', scipy.__version__, '| Pandas:', pandas.__version__, '| OpenCV:', cv2.__version__)"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

# 5. Run FAT verification harness
Write-Host "Running FAT verification harness..." -ForegroundColor Yellow
& $venvPython sim\run_fat_verification.py
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host "`n=== Stage 0 Bootstrap Complete! ===" -ForegroundColor Green

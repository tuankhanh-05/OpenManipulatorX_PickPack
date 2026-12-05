@echo off
cd /d "%~dp0"
echo OMX Studio - OpenManipulator-X Pick & Pack
where py >nul 2>nul
if %errorlevel%==0 (
  echo Starting local web server at http://localhost:8000
  echo Press Ctrl+C in this window to stop the simulation.
  py -m http.server 8000
) else (
  where python >nul 2>nul
  if %errorlevel%==0 (
    echo Starting local web server at http://localhost:8000
    echo Press Ctrl+C in this window to stop the simulation.
    python -m http.server 8000
  ) else (
    echo Python was not found. Install Python or run: npx serve .
    pause
  )
)

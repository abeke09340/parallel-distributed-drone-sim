@echo off
cd /d "%~dp0"
where py >nul 2>nul
if %errorlevel%==0 (
    py -3 scripts\launcher.py %*
) else (
    python scripts\launcher.py %*
)
pause

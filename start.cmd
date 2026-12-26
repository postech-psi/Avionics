@echo off
setlocal
where py >nul 2>&1
if errorlevel 1 (
    python "%~dp0start.py" %*
) else (
    py -3 "%~dp0start.py" %*
)
if not "%errorlevel%"=="0" (
    echo Check your Python installation and the error above.
    pause
    exit /b 1
)

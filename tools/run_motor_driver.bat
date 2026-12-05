@echo off
setlocal
cd /d "%~dp0.."

where python >nul 2>nul
if not errorlevel 1 (
    python tools\motor_driver.py %*
    goto :done
)

where py >nul 2>nul
if not errorlevel 1 (
    py -3 tools\motor_driver.py %*
    goto :done
)

echo Python not found. Please install Python 3 and pyserial.
pause
exit /b 1

:done
if errorlevel 1 pause
endlocal

@echo off
rem Build can3508 (Debug preset).
rem Requires cmake, ninja, arm-none-eabi-gcc, openocd in PATH
rem (CMake/Ninja from VS2022 are added to the user PATH).
setlocal
cd /d "%~dp0.."
cmake --preset Debug
if errorlevel 1 exit /b 1
cmake --build --preset Debug

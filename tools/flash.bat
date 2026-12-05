@echo off
rem Flash build\Debug\can3508.elf through the wireless CMSIS-DAP probe.
rem Wire the probe slave to the C board SWD port J8:
rem   pin1 SWDIO, pin2 SWCLK, pin3 GND, pin4 3.3V (5/6 shell GND).
setlocal
cd /d "%~dp0.."
if not exist "build\Debug\can3508.elf" (
  echo ELF not found: build\Debug\can3508.elf
  echo Run tools\build.bat first.
  exit /b 1
)
rem NOTE: use forward slashes inside -c; OpenOCD's Tcl parser would strip backslashes.
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg -c "adapter speed 500" -c "program build/Debug/can3508.elf verify reset exit"
if errorlevel 1 (
  echo.
  echo Flash FAILED. Check:
  echo   - probe State LED: red = wired mode, blue/green = wireless master/slave
  echo   - Device Manager shows "Horco CMSIS-DAP"
  echo   - SWD wiring: SWDIO, SWCLK, GND, 3.3V
  exit /b 1
)
echo Flash OK.

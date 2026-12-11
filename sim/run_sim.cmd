@echo off
rem run_sim.cmd - compile and run the self-checking testbench on Windows
rem (native Icarus Verilog in PATH).  Run from the project root:
rem     sim\run_sim.cmd
setlocal
set "IV=iverilog"
set "VV=vvp"
where %IV% >nul 2>nul
if errorlevel 1 (
  echo iverilog not found in PATH: simulation NOT verified on this machine
  exit /b 3
)
if not exist sim mkdir sim
%IV% -g2012 -Wall -o sim\dot4_mac_tb.vvp rtl\dot4_mac.v rtl\d4_chan.v tb\dot4_mac_tb.v
if errorlevel 1 exit /b 2
%VV% sim\dot4_mac_tb.vvp > sim\sim.log 2>&1
type sim\sim.log
findstr /b "PASS:" sim\sim.log >nul
if errorlevel 1 (
  echo SIMULATION FAILED
  exit /b 1
)
echo simulation log: sim\sim.log
exit /b 0

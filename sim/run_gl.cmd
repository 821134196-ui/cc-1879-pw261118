@echo off
rem run_gl.cmd - gate-level simulation of the synthesized netlist on Windows.
rem Run from the project root after synthesis:  sim\run_gl.cmd
rem Needs Icarus Verilog in PATH and yosys' simcells.v; set SIMCELLS if that
rem file is not next to the yosys installation.
setlocal
set "IV=iverilog"
set "VV=vvp"
if not defined SIMCELLS set "SIMCELLS=simcells.v"
if not exist syn\dot4_mac_generic.v (
  echo syn\dot4_mac_generic.v missing: run sim\run_synth.cmd first
  exit /b 3
)
if not exist "%SIMCELLS%" (
  echo %SIMCELLS% not found: gate-level simulation NOT verified on this machine
  exit /b 3
)
where %IV% >nul 2>nul
if errorlevel 1 (
  echo iverilog not found in PATH: gate-level simulation NOT verified on this machine
  exit /b 3
)
%IV% -g2012 -o sim\gl.vvp syn\dot4_mac_generic.v "%SIMCELLS%" tb\gl\dot4_mac_gl_tb.v
if errorlevel 1 exit /b 2
%VV% sim\gl.vvp > sim\gl.log 2>&1
type sim\gl.log
findstr /b "GL PASS:" sim\gl.log >nul
if errorlevel 1 (
  echo GATE-LEVEL SIMULATION FAILED
  exit /b 1
)
echo gate-level log: sim\gl.log
exit /b 0

@echo off
rem run_synth.cmd - generic synthesis and structural assertions on Windows.
rem Run from the project root:  sim\run_synth.cmd
setlocal
where yosys >nul 2>nul
if errorlevel 1 (
  echo yosys not found in PATH: synthesis NOT verified on this machine
  exit /b 3
)
yosys -s syn\synth.ys > syn\synth.log 2>&1
if errorlevel 1 (
  echo SYNTHESIS/ASSERTION FAILED, see syn\synth.log
  findstr /i "ERROR assert" syn\synth.log
  exit /b 1
)
echo SYNTHESIS OK ^(no latches, one multiplier^), log: syn\synth.log
findstr /c:"Number of cells" syn\synth.log
exit /b 0

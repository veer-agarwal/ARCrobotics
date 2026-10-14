@echo off
rem Run the Isaac Sim Phase 1 checks in WSL: unit tests, the source lock, and the parity
rem checkers against a headless Gazebo baseline (scripts/check_phase1.sh). Isaac Sim itself does
rem not run in WSL; this checks everything that does.
rem
rem   isaac-phase1-check.bat                 everything; Gazebo on ROS domain 77, never 42
rem   isaac-phase1-check.bat --domain 80     another domain for the Gazebo run
rem   isaac-phase1-check.bat --no-gazebo --domain 42
rem                                          checkers only, against a sim already running on 42
rem
rem Safe to copy to the desktop. ISAAC_REPO is the clone inside WSL; set it as an environment
rem variable only if the clone is not at ~/arc/isaac-sim.
setlocal
if not defined ISAAC_REPO set "ISAAC_REPO=~/arc/isaac-sim"

rem WSL distro: the first running one, else the default one, else Ubuntu-22.04 (docker-desktop skipped).
set "WSL_UTF8=1"
set "DISTRO="
for /f "usebackq delims=" %%D in (`wsl.exe -l --running -q 2^>nul`) do if not defined DISTRO call :pick "%%D"
if not defined DISTRO for /f "usebackq delims=" %%D in (`wsl.exe -l -q 2^>nul`) do if not defined DISTRO call :pick "%%D"
if not defined DISTRO set "DISTRO=Ubuntu-22.04"
wsl.exe -d %DISTRO% -e true >nul 2>&1 || set "DISTRO=Ubuntu-22.04"

title Isaac Sim Phase 1 checks
echo WSL distro [%DISTRO%], repository %ISAAC_REPO%
rem bash gets the repository as $0 and the arguments as "$@"; a leading ~ is the WSL home directory.
wsl.exe -d %DISTRO% -e bash -lc "cd -- \"${0/#\~/$HOME}\" && exec ./scripts/check_phase1.sh \"$@\"" "%ISAAC_REPO%" %*
set "RC=%ERRORLEVEL%"
echo.
if "%RC%"=="0" (echo All checks passed.) else (echo Checks failed with code %RC%; the log paths are above.)
pause
exit /b %RC%

:pick
set "NAME=%~1"
if "%NAME%"=="" goto :eof
if /i "%NAME:~0,14%"=="docker-desktop" goto :eof
set "DISTRO=%NAME%"
goto :eof

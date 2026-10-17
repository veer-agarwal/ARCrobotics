@echo off
rem Start the Sentry + Odin1 Gazebo simulation (Docker, scripts/run-sim.sh) in WSL, with a drive window.
rem PC convenience only: on Linux or a Jetson, run scripts/run-sim.sh directly.
rem
rem   odin1-sim.bat                       = run-sim.sh sim, then run-sim.sh drive in a second window
rem   odin1-sim.bat world:=test_arena     = run-sim.sh sim world:=test_arena (launch arguments)
rem   odin1-sim.bat build                 any run-sim.sh command (image, build, test, sim, teleop, drive,
rem                                       pitch, check, check-interfaces, shell) passes through
rem
rem When the simulation is up, a second window opens and drives the Sentry (W/S A/D Q/E, Shift boost,
rem Space stop, C chase/free camera). Closing that window ends only the driver; when the simulation
rem ends, the drive window closes. scripts/windows/with-drive-window.sh does both.
rem
rem SENTRY_REPO is the clone inside WSL. Set it as an environment variable, or edit the default below,
rem only if the clone is not at ~/arc/controls_odin1_nav. SENTRY_DRYRUN=1 prints the directory and the
rem arguments instead of running.
setlocal
rem GAZEBO_LITE=1 (Windows environment) reaches WSL too: lighter rendering, as --lite.
if defined GAZEBO_LITE if defined WSLENV (set "WSLENV=%WSLENV%:GAZEBO_LITE") else (set "WSLENV=GAZEBO_LITE")
if not defined SENTRY_REPO set "SENTRY_REPO=~/arc/controls_odin1_nav"

rem WSL distro: the first running one, else the default one, else Ubuntu-22.04 (docker-desktop skipped).
set "WSL_UTF8=1"
set "DISTRO="
for /f "usebackq delims=" %%D in (`wsl.exe -l --running -q 2^>nul`) do if not defined DISTRO call :pick "%%D"
if not defined DISTRO for /f "usebackq delims=" %%D in (`wsl.exe -l -q 2^>nul`) do if not defined DISTRO call :pick "%%D"
if not defined DISTRO set "DISTRO=Ubuntu-22.04"
wsl.exe -d %DISTRO% -e true >nul 2>&1 || set "DISTRO=Ubuntu-22.04"

rem Launch arguments alone mean "sim"; a run-sim.sh command passes through unchanged.
set "CMD=sim"
set "DEFAULT="
for %%C in (image build test sim teleop drive pitch check check-interfaces shell -h --help) do if /i "%~1"=="%%C" set "CMD="
set "RUN=exec"
if "%SENTRY_DRYRUN%"=="1" set "RUN=pwd && printf {%%s}"
echo WSL distro [%DISTRO%], repository %SENTRY_REPO%
rem bash gets the repository as $0 and the arguments as "$@"; a leading ~ is the WSL home directory.
wsl.exe -d %DISTRO% -e bash -lc "cd -- \"${0/#\~/$HOME}\" && %RUN% ./scripts/windows/with-drive-window.sh odin1 \"$@\"" "%SENTRY_REPO%" %CMD% %* %DEFAULT%
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" (
    echo.
    echo run-sim.sh exited with code %RC%.
    pause
)
exit /b %RC%

:pick
set "NAME=%~1"
if "%NAME%"=="" goto :eof
if /i "%NAME:~0,14%"=="docker-desktop" goto :eof
set "DISTRO=%NAME%"
goto :eof

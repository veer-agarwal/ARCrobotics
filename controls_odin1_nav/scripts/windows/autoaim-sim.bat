@echo off
rem Start the auto-aim simulation (native, scripts/run-autoaim.sh) in WSL, with a drive window.
rem PC convenience only: on Linux or a Jetson, run scripts/run-autoaim.sh directly.
rem
rem   autoaim-sim.bat                         = run-autoaim.sh run trajectory:=strafe gimbal_mode:=tracking
rem   autoaim-sim.bat trajectory:=keyboard gimbal_mode:=tracking   launch arguments alone mean "run";
rem                                           with trajectory:=keyboard the drive window drives the target
rem   autoaim-sim.bat build                   any run-autoaim.sh command (build, run, sweep, drive,
rem                                           drive-target) passes through; only run opens a drive window,
rem                                           and only when the run is drivable (gimbal_mode:=tracking or
rem                                           trajectory:=keyboard)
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

rem No arguments: the strafe trajectory with the gimbal emulation, so the Sentry can be driven.
set "CMD=run"
set "DEFAULT="
if "%~1"=="" set "DEFAULT=trajectory:=strafe gimbal_mode:=tracking"
if "%~1"=="--lite" if "%~2"=="" set "DEFAULT=trajectory:=strafe gimbal_mode:=tracking"
for %%C in (build run sweep drive drive-target -h --help) do if /i "%~1"=="%%C" set "CMD="
set "RUN=exec"
if "%SENTRY_DRYRUN%"=="1" set "RUN=pwd && printf {%%s}"
echo WSL distro [%DISTRO%], repository %SENTRY_REPO%
rem bash gets the repository as $0 and the arguments as "$@"; a leading ~ is the WSL home directory.
wsl.exe -d %DISTRO% -e bash -lc "cd -- \"${0/#\~/$HOME}\" && %RUN% ./scripts/windows/with-drive-window.sh autoaim \"$@\"" "%SENTRY_REPO%" %CMD% %* %DEFAULT%
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" (
    echo.
    echo run-autoaim.sh exited with code %RC%.
    pause
)
exit /b %RC%

:pick
set "NAME=%~1"
if "%NAME%"=="" goto :eof
if /i "%NAME:~0,14%"=="docker-desktop" goto :eof
set "DISTRO=%NAME%"
goto :eof

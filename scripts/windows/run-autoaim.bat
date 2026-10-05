@echo off
rem Build or run the auto-aim simulation (scripts/run-autoaim.sh) in WSL.
rem PC convenience only: on Linux or a Jetson, run scripts/run-autoaim.sh directly.
rem
rem   run-autoaim.bat                              = run-autoaim.sh run trajectory:=strafe
rem   run-autoaim.bat build                        = run-autoaim.sh build
rem   run-autoaim.bat run trajectory:=circle       = run-autoaim.sh run trajectory:=circle
rem   run-autoaim.bat sweep latency_s 0 0.05 -- trajectory:=constant
rem   run-autoaim.bat drive                        = run-autoaim.sh drive (gimbal_mode:=tracking runs)
rem   run-autoaim.bat trajectory:=spin             launch arguments alone mean "run"
rem
rem SENTRY_REPO is the clone inside WSL. Set it as an environment variable, or edit the default below,
rem only if the clone is not at ~/arc/controls_odin1_nav. SENTRY_DRYRUN=1 prints the directory and the
rem arguments instead of running.
setlocal
if not defined SENTRY_REPO set "SENTRY_REPO=~/arc/controls_odin1_nav"

rem WSL distro: the first running one, else the default one, else Ubuntu-22.04 (docker-desktop skipped).
set "WSL_UTF8=1"
set "DISTRO="
for /f "usebackq delims=" %%D in (`wsl.exe -l --running -q 2^>nul`) do if not defined DISTRO call :pick "%%D"
if not defined DISTRO for /f "usebackq delims=" %%D in (`wsl.exe -l -q 2^>nul`) do if not defined DISTRO call :pick "%%D"
if not defined DISTRO set "DISTRO=Ubuntu-22.04"
wsl.exe -d %DISTRO% -e true >nul 2>&1 || set "DISTRO=Ubuntu-22.04"

rem No arguments: run the strafe trajectory. Launch arguments alone mean "run"; a run-autoaim.sh
rem command (build, run, sweep, drive) passes through unchanged.
set "CMD=run"
set "DEFAULT="
if "%~1"=="" set "DEFAULT=trajectory:=strafe"
for %%C in (build run sweep drive -h --help) do if /i "%~1"=="%%C" set "CMD="
set "RUN=exec"
if "%SENTRY_DRYRUN%"=="1" set "RUN=pwd && printf {%%s}"
echo WSL distro [%DISTRO%], repository %SENTRY_REPO%
rem bash gets the repository as $0 and the arguments as "$@"; a leading ~ is the WSL home directory.
wsl.exe -d %DISTRO% -e bash -lc "cd -- \"${0/#\~/$HOME}\" && %RUN% ./scripts/run-autoaim.sh \"$@\"" "%SENTRY_REPO%" %CMD% %* %DEFAULT%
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

@echo off
rem Start the combined simulation in WSL, with a drive window: the Sentry + Odin1 nav sim and the
rem auto-aim sim on one robot (Docker, scripts/run-sim.sh combined, combined_sim.launch.py).
rem PC convenience only: on Linux or a Jetson, run scripts/run-sim.sh combined directly.
rem
rem   combined-sim.bat                        = run-sim.sh combined, then run-sim.sh control in a second window
rem   combined-sim.bat trajectory:=strafe     launch arguments alone mean "combined" (combined_sim.launch.py:
rem                                           start:=red, gimbal_mode:=fixed, headless:=true, ...)
rem   combined-sim.bat --lite                 lighter rendering for WSL2 (no RViz; closer to real time)
rem   combined-sim.bat build                  any run-sim.sh command (image, build, test, sim, combined,
rem                                           teleop, drive, control, pitch, check, check-interfaces, shell)
rem                                           passes through
rem
rem Docker Desktop is started first if WSL cannot reach Docker. Once (and after pulling new files):
rem   run-sim.sh build, run-autoaim-docker.sh image, run-autoaim-docker.sh build
rem
rem When the simulation is up, a second window opens with the one controller: W/A/S/D + Q/E drive the
rem Sentry and I/J/K/L + U/O robot 2 at the same time, the arrow keys spin robot 2 (Left/Right start,
rem Up faster, Down stop), Space stops both, H shows every key. The Sentry's gimbal keeps aiming at
rem robot 2's plates. Closing that window ends only the controller; when the simulation ends, it closes.
rem scripts/windows/with-drive-window.sh does both. Stop the simulation with Ctrl+C in this window.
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

rem Launch arguments alone mean "combined"; a run-sim.sh command passes through unchanged.
set "CMD=combined"
for %%C in (image build test sim combined teleop drive control pitch check check-interfaces shell -h --help) do if /i "%~1"=="%%C" set "CMD="
set "RUN=exec"
if "%SENTRY_DRYRUN%"=="1" set "RUN=pwd && printf {%%s}"
echo WSL distro [%DISTRO%], repository %SENTRY_REPO%
if not "%SENTRY_DRYRUN%"=="1" call :ensure_docker
rem bash gets the repository as $0 and the arguments as "$@"; a leading ~ is the WSL home directory.
wsl.exe -d %DISTRO% -e bash -lc "cd -- \"${0/#\~/$HOME}\" && %RUN% ./scripts/windows/with-drive-window.sh odin1 \"$@\"" "%SENTRY_REPO%" %CMD% %*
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

rem Start Docker Desktop when WSL cannot reach Docker, and wait up to 3 minutes for it.
:ensure_docker
wsl.exe -d %DISTRO% -e bash -lc "docker info >/dev/null 2>&1" && goto :eof
set "DD="
if exist "%LOCALAPPDATA%\Programs\DockerDesktop\Docker Desktop.exe" set "DD=%LOCALAPPDATA%\Programs\DockerDesktop\Docker Desktop.exe"
if not defined DD if exist "%ProgramFiles%\Docker\Docker\Docker Desktop.exe" set "DD=%ProgramFiles%\Docker\Docker\Docker Desktop.exe"
if not defined DD (
    echo Docker is not reachable from WSL and Docker Desktop was not found; start Docker first.
    goto :eof
)
echo Starting Docker Desktop ...
start "" "%DD%"
for /l %%i in (1,1,60) do (
    wsl.exe -d %DISTRO% -e bash -lc "docker info >/dev/null 2>&1" && goto :docker_up
    timeout /t 3 /nobreak >nul
)
echo Docker did not come up within 3 minutes; run-sim.sh will say what is missing.
goto :eof
:docker_up
echo Docker is up.
goto :eof

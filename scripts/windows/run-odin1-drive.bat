@echo off
rem Drive the running Odin1 sim from the keyboard: run-sim.sh drive (teleop_twist_keyboard on /cmd_vel).
rem Start the sim first (run-odin1-sim.bat), then open this in a second window.
rem PC convenience only. Distribution and SENTRY_REPO handling: see run-odin1-sim.bat.
call "%~dp0run-odin1-sim.bat" drive
exit /b %ERRORLEVEL%

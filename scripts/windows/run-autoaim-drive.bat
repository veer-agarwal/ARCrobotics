@echo off
rem Drive the Sentry in a running auto-aim sim from the keyboard: run-autoaim.sh drive.
rem Only for gimbal_mode:=tracking runs (run-autoaim.bat run gimbal_mode:=tracking); the target is not driven.
rem PC convenience only. Distribution and SENTRY_REPO handling: see run-autoaim.bat.
call "%~dp0run-autoaim.bat" drive
exit /b %ERRORLEVEL%

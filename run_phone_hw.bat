@echo off
rem Phone camera and audio + simulation + Uno on USB.
call "%~dp0run_project.bat" -Com COM5 -NoTracker -Bridge %*
pause

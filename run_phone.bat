@echo off
rem Phone camera and audio + simulation.
call "%~dp0run_project.bat" -Com none -NoTracker -Bridge %*
pause

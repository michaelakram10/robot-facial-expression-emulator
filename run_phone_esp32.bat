@echo off
rem Phone + ESP32 drives the head; laptop shows the simulation only.
call "%~dp0run_project.bat" -Com none -NoTracker %*
pause

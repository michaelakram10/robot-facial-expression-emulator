@echo off
rem Laptop camera + simulation + Uno on USB (COM5).
call "%~dp0run_project.bat" -Com COM5 %*
pause

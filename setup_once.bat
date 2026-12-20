@echo off
rem Run once: lets the phone reach this laptop and puts MATLAB on the fast graphics card.
net session >nul 2>&1 || (powershell -NoProfile -Command "Start-Process '%~f0' -Verb RunAs" & exit /b)
powershell -NoProfile -Command "Remove-NetFirewallRule -DisplayName 'RobotHead*' -ErrorAction SilentlyContinue; New-NetFirewallRule -DisplayName 'RobotHead phone UDP' -Direction Inbound -Protocol UDP -LocalPort 5005,5006,5010 -RemoteAddress LocalSubnet -Action Allow | Out-Null; Write-Host 'Firewall rule added.'"
for %%F in (MATLAB.exe MATLABWindow.exe) do reg add "HKCU\Software\Microsoft\DirectX\UserGpuPreferences" /v "M:\Matlab\bin\win64\%%F" /t REG_SZ /d "GpuPreference=2;" /f >nul
echo MATLAB set to the high-performance graphics card. Close MATLAB before the next run.
pause

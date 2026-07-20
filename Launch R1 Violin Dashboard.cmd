@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File "%~dp0scripts\windows\launch_app.ps1" -ProjectRoot "%~dp0."
exit /b %errorlevel%

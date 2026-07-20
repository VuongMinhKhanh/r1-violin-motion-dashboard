@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\windows\install_shortcut.ps1" -ProjectRoot "%~dp0."
set "rc=%errorlevel%"
if not "%rc%"=="0" pause
endlocal & exit /b %rc%

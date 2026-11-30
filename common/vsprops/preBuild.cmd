@echo off
rem Generate fork metadata without relying on official release tags.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0..\..\SindenLightgun\build\Write-BuildVersion.ps1" -OutputDirectory "%~1"
exit /b %errorlevel%

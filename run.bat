@echo off
cd /d "%~dp0"
python conveyor_ui.py %*
if errorlevel 1 pause

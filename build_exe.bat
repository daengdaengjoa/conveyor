@echo off
cd /d "%~dp0"
python -m pip install pyserial pyinstaller
python -m PyInstaller --noconfirm --onefile --windowed --name ConveyorControl conveyor_ui.py
echo.
echo Output: %~dp0dist\ConveyorControl.exe
pause

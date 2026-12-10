@echo off
setlocal
pip install -r requirements.txt
if exist "icon.png" (
    echo Converting icon.png to icon.ico...
    python ..\apply_icon.py icon.png
)
set ICON_FLAG=
if exist "icon.ico" set ICON_FLAG=--icon=icon.ico
pyinstaller --noconfirm --onedir --windowed --name Error404Companion %ICON_FLAG% --add-data "shell_ui.html;." --add-data "icon.ico;." main.py
echo.
echo Build complete: dist\Error404Companion\Error404Companion.exe
pause

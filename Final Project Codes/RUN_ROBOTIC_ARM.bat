@echo off
setlocal

REM Starts the Python GUI from the project root folder.
REM Keep this BAT file next to the glove_arm_control folder.

title Robotic Arm Control System

echo ==================================================
echo        Robotic Arm Control System Launcher
echo ==================================================
echo.

set "ROOT=%~dp0"
set "APP_DIR=%ROOT%glove_arm_control"
set "MAIN_FILE=%APP_DIR%\gui_v1_main.py"

if not exist "%APP_DIR%" (
    echo ERROR: Folder not found:
    echo %APP_DIR%
    echo.
    echo Put this BAT file in the main project folder:
    echo Final Project Codes
    pause
    exit /b 1
)

if not exist "%MAIN_FILE%" (
    echo ERROR: gui_v1_main.py was not found:
    echo %MAIN_FILE%
    echo.
    echo Check that the project structure is correct.
    pause
    exit /b 1
)

cd /d "%APP_DIR%"

where py >nul 2>nul
if %errorlevel%==0 (
    echo Starting GUI with: py -3
    py -3 gui_v1_main.py
    goto end
)

where python >nul 2>nul
if %errorlevel%==0 (
    echo Starting GUI with: python
    python gui_v1_main.py
    goto end
)

echo ERROR: Python was not found on this computer.
echo Install Python and make sure "py" or "python" is available in PATH.
pause
exit /b 1

:end
echo.
echo GUI closed.
pause
endlocal

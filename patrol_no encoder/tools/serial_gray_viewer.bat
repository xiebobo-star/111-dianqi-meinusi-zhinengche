@echo off
setlocal EnableExtensions
rem TC264 串口灰度图接收器
rem 双击本文件 = 先弹出选串口界面：上下键选串口，左右键换波特率，Enter 开始，Esc 退出
rem 也可以一步到位（跳过界面）：serial_gray_viewer.bat COM5 [波特率] [其它 python 参数...]
rem   例：serial_gray_viewer.bat COM5 460800 --scale 3
cd /d "%~dp0"
title TC264 串口灰度图

set "PY="
where python >nul 2>nul
if %errorlevel%==0 set "PY=python"
if not defined PY (
    where py >nul 2>nul
    if not errorlevel 1 (
        set "PY=py -3"
    )
)
if not defined PY goto NOPY
%PY% -c "import sys" >nul 2>nul
if errorlevel 1 goto NOPY

if not "%~1"=="" goto DIRECT

:TUI
set "TMPF=%TEMP%\tc264_port_sel.txt"
if exist "%TMPF%" del "%TMPF%" >nul 2>nul
%PY% "%~dp0serial_port_tui.py" --out "%TMPF%" >nul
if errorlevel 1 goto CANCEL
if not exist "%TMPF%" goto CANCEL
set "SEL="
set /p SEL=<"%TMPF%"
del "%TMPF%" >nul 2>nul
if not defined SEL goto CANCEL
echo.
echo [启动] %PY% serial_gray_viewer.py %SEL%
echo.
%PY% "%~dp0serial_gray_viewer.py" %SEL%
goto END

:DIRECT
set "BAUD=%~2"
if "%BAUD%"=="" set "BAUD=460800"
%PY% "%~dp0serial_gray_viewer.py" --port %~1 --baud %BAUD% %3 %4 %5 %6 %7 %8 %9
goto END

:NOPY
echo.
echo [X] 没找到能用的 Python 3。
echo     去 python.org 装一个，安装时勾选 "Add python.exe to PATH"，再双击本文件。
echo.
pause
exit /b 2

:CANCEL
echo 已取消，没有启动。

:END
echo.
pause

@echo off
rem ============================================================
rem  ONE COMMAND: build (incremental) -> run -> plot -> open image
rem  Works from any current directory.
rem    D:\user\robomaster\code\tinympc\mpc_test\go.bat
rem  (set NO_OPEN=1 to skip auto-opening the image)
rem ============================================================
chcp 65001 >nul
set PYTHONIOENCODING=utf-8
setlocal
set "HERE=%~dp0"
set "LOG=%HERE%output\run.log"
set "SVG=%HERE%output\run_plot.svg"

echo [go] build (incremental) ...
powershell -NoProfile -ExecutionPolicy Bypass -File "%HERE%tools\build_gcc.ps1"
if errorlevel 1 goto :fail

echo [go] run ...
powershell -NoProfile -ExecutionPolicy Bypass -File "%HERE%tools\run.ps1"
if errorlevel 1 goto :fail

set "PY=python"
where python >nul 2>nul
if errorlevel 1 set "PY=D:\Program Files\python\python.exe"
echo [go] plot ...
"%PY%" "%HERE%tools\plot_mpc.py" "%LOG%" -o "%SVG%" --umin -2 --umax 2
if errorlevel 1 goto :fail

echo.
echo [go] DONE. image: %SVG%
if defined NO_OPEN goto :end
start "" "%SVG%"
:end
exit /b 0

:fail
echo.
echo [go] FAILED. exit code = %errorlevel%
exit /b 1

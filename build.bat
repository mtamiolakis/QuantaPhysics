@echo off
rem Builds the engine, tests and samples: build.bat [Debug, Release or Profile]. Release by default.

setlocal
set "CONFIG=%~1"
if "%CONFIG%"=="" set "CONFIG=Release"

call cmake -S "%~dp0." -B "%~dp0build" || goto failed
call cmake --build "%~dp0build" --config %CONFIG% --parallel || goto failed

echo.
echo Done. The programs are in build\bin\%CONFIG%.
pause
exit /b 0

:failed
echo.
echo Failed. You need Git, Visual Studio with the C++ workload and CMake 3.25 or newer, or 4.2 or newer for Visual Studio 2026.
pause
exit /b 1

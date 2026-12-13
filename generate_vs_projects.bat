@echo off
rem Generates a solution for the newest installed Visual Studio in the build folder.
rem Arguments go to CMake, for example: generate_vs_projects.bat -DQUANTA_BUILD_SAMPLES=OFF

call cmake -S "%~dp0." -B "%~dp0build" %*
if errorlevel 1 (
    echo.
    echo Failed. You need Git, Visual Studio with the C++ workload and CMake 3.25 or newer, or 4.2 or newer for Visual Studio 2026.
    pause
    exit /b 1
)

echo.
echo Done. Open the Quanta solution in the build folder.
pause

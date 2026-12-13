@echo off
rem Builds and runs the unit tests in Debug and Release, and compiles the manual's examples.

setlocal
set "BUILD=%~dp0build"
set "DEBUG_RESULT=FAILED"
set "RELEASE_RESULT=FAILED"

call cmake -S "%~dp0." -B "%BUILD%" || goto summary

call :run Debug && set "DEBUG_RESULT=passed"
call :run Release && set "RELEASE_RESULT=passed"

:summary
echo.
echo Debug:   %DEBUG_RESULT%
echo Release: %RELEASE_RESULT%
pause
if not "%DEBUG_RESULT%%RELEASE_RESULT%"=="passedpassed" exit /b 1
exit /b 0

:run
echo.
echo ---- %1 ----
call cmake --build "%BUILD%" --config %1 --target QuantaTests QuantaDocsExamples --parallel || exit /b 1
call ctest --test-dir "%BUILD%" -C %1 --output-on-failure --no-tests=error || exit /b 1
exit /b 0

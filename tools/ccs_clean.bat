@echo off
setlocal
set "CLEAN_MODE=%~1"
shift
:next
if "%~1"=="" exit /b 0
if not exist "%~1" goto advance
if /i "%CLEAN_MODE%"=="files" (
    del /f "%~1" >nul 2>&1
) else (
    rmdir /s /q "%~1" >nul 2>&1
)
if exist "%~1" (
    echo ERROR: Failed to remove "%~1". 1>&2
    exit /b 1
)
:advance
shift
goto next

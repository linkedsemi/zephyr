@echo off
rem ============================================================
rem  build_lsraptor.bat - Double-click to build bringup_tick (lsraptor_evb)
rem  Locates Git Bash automatically, then runs build_lsraptor.sh
rem ============================================================
setlocal
set "SCRIPT_DIR=%~dp0"
set "SH_SCRIPT=%SCRIPT_DIR%build_lsraptor.sh"

set "BASH="
for %%D in ("D:\Program Files\Git\bin\bash.exe" "%ProgramFiles%\Git\bin\bash.exe" "%ProgramFiles(x86)%\Git\bin\bash.exe" "%LocalAppData%\Programs\Git\bin\bash.exe" "%USERPROFILE%\scoop\apps\git\current\bin\bash.exe") do (
    if not defined BASH if exist "%%~D" set "BASH=%%~D"
)
if not defined BASH (
    echo Git Bash not found. Please run the .sh manually in Git Bash:
    echo   bash "%SH_SCRIPT%"
    pause
    exit /b 1
)

"%BASH%" "%SH_SCRIPT%"
set "RC=%ERRORLEVEL%"

echo.
if "%RC%"=="0" (
    echo Build finished OK.
) else (
    echo Build FAILED, see messages above.
)
pause
endlocal & exit /b %RC%

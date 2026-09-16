@echo off
rem ============================================================
rem  build_lsraptor.bat - Double-click to build bringup_uart12 (lsraptor_evb)
rem  Locates Git Bash automatically, then runs build_lsraptor.sh
rem
rem  Optional mode:  build_lsraptor.bat irq
rem                  build_lsraptor.bat loopback
rem  (no argument = poll)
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
    echo   bash "%SH_SCRIPT%" [poll^|irq^|loopback]
    pause
    exit /b 1
)

rem 透传第一个参数（模式）；不给则脚本自己默认 poll
"%BASH%" "%SH_SCRIPT%" %1
set "RC=%ERRORLEVEL%"

echo.
if "%RC%"=="0" (
    echo Build finished OK.
) else (
    echo Build FAILED, see messages above.
)
pause
endlocal & exit /b %RC%

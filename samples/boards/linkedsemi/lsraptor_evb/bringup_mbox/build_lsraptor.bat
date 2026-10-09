@echo off
rem ============================================================
rem  build_lsraptor.bat - Double-click to build bringup_mbox (lsraptor_evb)
rem  Locates Git Bash automatically, then runs build_lsraptor.sh
rem
rem  Optional mode:  build_lsraptor.bat probe
rem                  build_lsraptor.bat self
rem                  build_lsraptor.bat echo
rem                  build_lsraptor.bat regionc
rem  (no argument = probe)
rem
rem  上板顺序：先 probe 把中断方向与寄存器语义钉死，再跑 self。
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
    echo   bash "%SH_SCRIPT%" [probe^|self^|echo^|regionc]
    pause
    exit /b 1
)

rem 透传第一个参数（模式）；不给则脚本自己默认 probe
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

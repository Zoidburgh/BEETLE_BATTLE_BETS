@echo off
echo ========================================
echo BEETLE BATTLE - BUILD + SEED + UPLOAD TO PLAYTEST
echo ========================================
echo.

cd /d "%~dp0"

echo [1/4] Building with PyInstaller (RELEASE - no console)...
pyinstaller --clean -y beetle_battle_release.spec
if errorlevel 1 (
    echo BUILD FAILED!
    pause
    exit /b 1
)

echo.
echo [2/4] Pre-warming the kernel cache seed...
echo       The game window opens, loads, and CLOSES BY ITSELF at the title.
echo       First time takes a while (everything compiles) - don't touch it.
echo.
pushd dist\BeetleBattle
start "" /wait BeetleBattle.exe --prewarm-seed
popd

set SEED=dist\BeetleBattle\kernel_cache_seed
set SEEDCOUNT=0
for /f %%A in ('dir /s /b /a-d "%SEED%" 2^>nul ^| find /c /v ""') do set SEEDCOUNT=%%A
if "%SEEDCOUNT%"=="0" (
    echo.
    echo WARNING: the seed folder is EMPTY - the prewarm run did not save.
    echo The build still works, new players just compile on first launch.
    echo.
    choice /m "Upload anyway"
    if errorlevel 2 exit /b 1
) else (
    echo Seed OK: %SEEDCOUNT% cache files in %SEED%
)

echo.
echo [3/4] Cleaning dev files out of the build folder...
del /q "dist\BeetleBattle\boot_log.txt" 2>nul
del /q "dist\BeetleBattle\boot_log_fresh.txt" 2>nul
del /q "dist\BeetleBattle\boot_history.csv" 2>nul
del /q "dist\BeetleBattle\last_exit.txt" 2>nul
del /q "dist\BeetleBattle\perf_log.txt" 2>nul
del /q "dist\BeetleBattle\crash_log.txt" 2>nul

echo.
choice /m "Run TEST_SEED.bat first (recommended: checks the seed works from another folder)"
if errorlevel 2 goto upload
call TEST_SEED.bat nopause
choice /m "Seed test looked good - continue to upload"
if errorlevel 2 exit /b 1

:upload
if not exist "steamcmd\steamcmd.exe" (
    echo ERROR: steamcmd.exe not found in steamcmd folder!
    pause
    exit /b 1
)
echo.
echo [4/4] Uploading to Playtest app (4318480)...
set /p STEAM_USER="Enter Steam username: "
echo.
cd steamcmd
steamcmd.exe +login %STEAM_USER% +run_app_build ..\steamcmd\app_build_playtest.vdf +quit
cd ..

echo.
echo ========================================
echo PLAYTEST UPLOAD COMPLETE!
echo ========================================
echo Go to Steamworks to set the build live on the default branch.
echo.
pause

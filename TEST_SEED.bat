@echo off
REM Checks the shipped kernel cache seed works like a NEW PLAYER would see it:
REM copies the build to a different folder (different install path) and
REM launches it with an EMPTY cache folder. The boot log should show
REM "SEEDED this launch" and a load time close to a normal warm launch
REM (not the ~70-95s cold compile). Copy the same test folder to the mini PC
REM to check a different CPU too (run TEST_SEED_HERE.bat inside it).

cd /d "%~dp0"
set T=%TEMP%\bb_seedtest
if not exist "dist\BeetleBattle\BeetleBattle.exe" (
    echo No build found - run BUILD_PLAYTEST.bat first.
    if not "%1"=="nopause" pause
    exit /b 1
)
echo Copying build to %T% ...
rmdir /s /q "%T%" 2>nul
xcopy /e /i /q /y "dist\BeetleBattle" "%T%\BeetleBattle" >nul

> "%T%\BeetleBattle\TEST_SEED_HERE.bat" (
    echo @echo off
    echo cd /d "%%~dp0"
    echo rmdir /s /q "%%~dp0..\seedtest_cache" 2^>nul
    echo del /q "%%~dp0..\seed_state.txt" "%%~dp0..\last_exit.txt" 2^>nul
    echo echo Launching with an EMPTY cache - close the game window once the title shows.
    echo start "" /wait BeetleBattle.exe --cachedir "%%~dp0..\seedtest_cache"
    echo type boot_log.txt ^| findstr /c:"shipped cache seed" /c:"first title frame" /c:"kernel cache at boot"
    echo pause
)

echo.
echo Launching the copy with an EMPTY cache folder...
echo CLOSE THE GAME WINDOW once the title screen shows.
pushd "%T%\BeetleBattle"
rmdir /s /q "%T%\seedtest_cache" 2>nul
start "" /wait BeetleBattle.exe --cachedir "%T%\seedtest_cache"
popd

echo.
echo ===== RESULT (from the copy's boot_log.txt) =====
type "%T%\BeetleBattle\boot_log.txt" | findstr /c:"shipped cache seed" /c:"first title frame" /c:"kernel cache at boot"
echo.
echo GOOD = "SEEDED this launch" and first title frame well under the cold
echo ~70s (laptop) / ~95s (mini). To test the mini's CPU: copy the folder
echo %T%\BeetleBattle to the mini and double-click TEST_SEED_HERE.bat in it.
if not "%1"=="nopause" pause

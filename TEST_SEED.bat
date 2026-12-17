@echo off
REM Checks the shipped kernel cache seed works like a NEW PLAYER would see it:
REM copies the build to a different folder (different install path) and
REM launches it with an EMPTY cache folder. The boot log should show
REM "SEEDED this launch" and a load time close to a normal warm launch
REM (not the ~70-95s cold compile). The copy also gets TEST_SEED_HERE.bat:
REM copy the whole test folder to the mini PC and run it there to check a
REM different CPU too.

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
copy /y "TEST_SEED_HERE.bat" "%T%\BeetleBattle\TEST_SEED_HERE.bat" >nul

echo.
echo Launching the copy with an EMPTY cache folder...
echo CLOSE THE GAME WINDOW once the title screen shows.
pushd "%T%\BeetleBattle"
start "" /wait BeetleBattle.exe --cachedir "%T%\seedtest_cache"
popd

for /f "usebackq delims=" %%D in (`powershell -NoProfile -Command "[Environment]::GetFolderPath('MyDocuments')"`) do set DOCS=%%D
echo.
echo ===== RESULT (Documents\BeetleBattle Logs\boot_log.txt) =====
type "%DOCS%\BeetleBattle Logs\boot_log.txt" | findstr /c:"shipped cache seed" /c:"first title frame" /c:"kernel cache at boot"
echo.
echo GOOD = "SEEDED this launch" and first title frame well under the cold
echo ~70s (laptop) / ~95s (mini). To test the mini's CPU: copy the folder
echo %T%\BeetleBattle to the mini and double-click TEST_SEED_HERE.bat in it.
if not "%1"=="nopause" pause

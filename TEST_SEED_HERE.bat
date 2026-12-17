@echo off
REM Copied into the TEST_SEED.bat test folder. Double-click it on ANOTHER PC
REM (e.g. the mini) to check the shipped kernel cache seed works on that CPU.
cd /d "%~dp0"
rmdir /s /q "%~dp0..\seedtest_cache" 2>nul
del /q "%~dp0..\seed_state.txt" "%~dp0..\last_exit.txt" 2>nul
echo Launching with an EMPTY cache - CLOSE THE GAME WINDOW once the title shows.
start "" /wait BeetleBattle.exe --cachedir "%~dp0..\seedtest_cache"
for /f "usebackq delims=" %%D in (`powershell -NoProfile -Command "[Environment]::GetFolderPath('MyDocuments')"`) do set DOCS=%%D
echo.
echo ===== RESULT (Documents\BeetleBattle Logs\boot_log.txt) =====
type "%DOCS%\BeetleBattle Logs\boot_log.txt" | findstr /c:"shipped cache seed" /c:"first title frame" /c:"kernel cache at boot"
echo.
echo GOOD = "SEEDED this launch" and a first title frame far below a cold compile (~95s on the mini).
pause

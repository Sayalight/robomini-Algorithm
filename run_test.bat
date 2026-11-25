@echo off
setlocal
cd /d "%~dp0"
set PY=C:\Users\Administrator\.workbuddy\binaries\python\envs\robomini\Scripts\python.exe

:menu
echo.
echo === RoboMini vision test menu ===
echo  1  Algorithm self-test (48 synthetic scenes)
echo  2  Generate BLUE demo image and open it
echo  3  Generate RED demo image and open it
echo  4  Camera realtime detection (index 0, press q to quit)
echo  5  Camera smoke test (10 frames, no window)
echo  6  Camera realtime + RECORD video to captures/
echo  0  Exit
echo.
set /p choice=Select: 

if "%choice%"=="1" goto selftest
if "%choice%"=="2" goto blue
if "%choice%"=="3" goto red
if "%choice%"=="4" goto camera
if "%choice%"=="5" goto smoke
if "%choice%"=="6" goto record
if "%choice%"=="0" goto end
echo Invalid selection.
goto menu

:selftest
"%PY%" tests\test_detector.py
pause
goto menu

:blue
"%PY%" main.py --source synthetic --color blue --rotation 30 --active 0 --done 1,2 --save samples\demo_blue.png --no-display
start "" "samples\demo_blue.png"
goto menu

:red
"%PY%" main.py --source synthetic --color red --rotation 55 --active 3 --done 0,4 --save samples\demo_red.png --no-display
start "" "samples\demo_red.png"
goto menu

:camera
"%PY%" main.py --source camera --index 0 --color blue
goto menu

:smoke
"%PY%" tests\test_camera_smoke.py
pause
goto menu

:record
"%PY%" main.py --source camera --index 0 --color blue --record
goto menu

:end
endlocal

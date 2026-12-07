@echo off
rem ===========================================================================
rem  Build the grblHAL simulator on Windows with MinGW-w64 GCC (w64devkit).
rem  The simulator's Windows port needs GCC (unistd.h, dirent.h, GNU attributes);
rem  MSVC does not work.
rem  Usage : twin\windows\build_grblhal_sim.bat [path\to\grblhal-sim] [path\to\w64devkit]
rem  Needs : w64devkit (github.com/skeeto/w64devkit, portable, no admin)
rem          CMake (pip install --user cmake)
rem  Output: <grblhal-sim>\build\grblHAL_sim.exe
rem  NOTE  : keep this file ASCII + CRLF (cmd.exe cannot parse UTF-8 / LF).
rem ===========================================================================
setlocal
set "SIMDIR=%~1"
if "%SIMDIR%"=="" set "SIMDIR=%~dp0..\..\..\grblhal-sim"
set "W64=%~2"
if "%W64%"=="" set "W64=%~dp0..\..\..\tools\w64devkit"
if not exist "%W64%\bin\gcc.exe" (echo [ERROR] gcc not found in %W64%\bin & exit /b 1)
set "PATH=%W64%\bin;%PATH%"

where cmake >nul 2>nul || set "PATH=%APPDATA%\Python\Python312\Scripts;%PATH%"
where cmake >nul 2>nul || (echo [ERROR] cmake not found: pip install --user cmake & exit /b 1)

cd /d "%SIMDIR%" || exit /b 1
if exist build\CMakeCache.txt findstr /c:"NMake" build\CMakeCache.txt >nul && rmdir /s /q build
if not exist build mkdir build
cd build
cmake .. -G "Unix Makefiles" -DCMAKE_MAKE_PROGRAM=make -DCMAKE_C_COMPILER=gcc -DCMAKE_BUILD_TYPE=Release || exit /b 1
make -j8 || exit /b 1
echo.
echo [OK] %CD%\grblHAL_sim.exe

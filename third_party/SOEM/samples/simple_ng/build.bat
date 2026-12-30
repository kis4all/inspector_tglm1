@echo off
REM Build script for simple_ng_mod on Windows
REM This assumes you have built SOEM using CMake and Visual Studio

echo Building simple_ng_mod for LS Mecapion L7NH torque control...

REM Check if Visual Studio Developer Command Prompt is available
if defined VCINSTALLDIR (
    echo Using Visual Studio environment
) else (
    echo Please run this script from Visual Studio Developer Command Prompt
    exit /b 1
)

REM Set build directory - adjust path as needed
set BUILDDIR=..\..\build\default

REM Check if SOEM library exists
if not exist "%BUILDDIR%\lib\soem.lib" (
    echo SOEM library not found. Please build SOEM first.
    echo Run cmake and build SOEM from the root directory.
    exit /b 1
)

REM Create build directory if it doesn't exist
if not exist build mkdir build

REM Build the executable
cl /I..\..\include /I%BUILDDIR%\include simple_ng_mod.c %BUILDDIR%\lib\soem.lib /link /LIBPATH:%BUILDDIR%\lib /OUT:simple_ng_mod.exe

if %ERRORLEVEL% EQU 0 (
    echo Build successful!
    echo Run with: simple_ng_mod.exe ^<interface^>
) else (
    echo Build failed!
    exit /b 1
)
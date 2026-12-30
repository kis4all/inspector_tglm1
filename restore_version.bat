@echo off
rem Restore a previous Inspector version
rem   restore_version.bat            -> list saved versions
rem   restore_version.bat 1.0.0      -> replace bin\inspector.exe with bin\inspector_v1.0.0.exe
rem   restore_version.bat 1.0.0 src  -> also restore src\ and CMakeLists.txt from versions\v1.0.0
rem The current bin\inspector.exe is backed up to bin\inspector_before_restore.exe
setlocal
cd /d "%~dp0"
if "%~1"=="" goto :list
set "VER=%~1"
if not exist "bin\inspector_v%VER%.exe" (
  echo bin\inspector_v%VER%.exe not found.
  goto :list_fail
)
tasklist /fi "imagename eq inspector.exe" 2>nul | find /i "inspector.exe" >nul
if not errorlevel 1 (
  echo inspector.exe is running. Close the program and try again.
  exit /b 1
)
if exist "bin\inspector.exe" copy /y "bin\inspector.exe" "bin\inspector_before_restore.exe" >nul
copy /y "bin\inspector_v%VER%.exe" "bin\inspector.exe" >nul || exit /b 1
echo bin\inspector.exe restored to v%VER%
if /i not "%~2"=="src" exit /b 0
if not exist "versions\v%VER%\src" (
  echo versions\v%VER%\src not found.
  exit /b 1
)
robocopy "versions\v%VER%\src" "src" /mir /njh /njs /nfl /ndl >nul
copy /y "versions\v%VER%\CMakeLists.txt" "CMakeLists.txt" >nul
echo src and CMakeLists.txt restored to v%VER%
exit /b 0

:list
echo Saved versions:
dir /b bin\inspector_v*.exe
echo.
echo Usage: restore_version.bat ^<version^> [src]
exit /b 0

:list_fail
dir /b bin\inspector_v*.exe
exit /b 1

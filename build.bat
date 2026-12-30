@echo off
rem Build bin\inspector.exe (runs build_opencv.bat first if OpenCV is missing)
setlocal
cd /d "%~dp0"
call tools\vsenv.bat || exit /b 1
if not exist "third_party\opencv" (
  echo OpenCV not built yet - running build_opencv.bat
  call build_opencv.bat || exit /b 1
)
cmake -S . -B build -G "%GEN%" -DCMAKE_BUILD_TYPE=Release || exit /b 1
cmake --build build --config Release --target inspector qr_selftest || exit /b 1
echo.
echo Done: %~dp0bin\inspector.exe

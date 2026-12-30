@echo off
rem Build OpenCV 4.12 + contrib(wechat_qrcode), minimal modules, install to third_party\opencv (run once)
setlocal
cd /d "%~dp0"
call tools\vsenv.bat || exit /b 1
set "SRC=%~dp0third_party\opencv_src"
set "CONTRIB=%~dp0third_party\opencv_contrib_src\modules"
set "BLD=%~dp0build_opencv"
set "INST=%~dp0third_party\opencv"

rem OpenCV sources are not in the git repository - download 4.12.0 if missing
if not exist "%SRC%\CMakeLists.txt" (
  git clone --depth 1 --branch 4.12.0 https://github.com/opencv/opencv.git "%SRC%" || exit /b 1
)
if not exist "%CONTRIB%\wechat_qrcode" (
  git clone --depth 1 --branch 4.12.0 https://github.com/opencv/opencv_contrib.git "%~dp0third_party\opencv_contrib_src" || exit /b 1
)

cmake -S "%SRC%" -B "%BLD%" -G "%GEN%" -DCMAKE_BUILD_TYPE=Release ^
  -DCMAKE_INSTALL_PREFIX="%INST%" ^
  -DOPENCV_EXTRA_MODULES_PATH="%CONTRIB%" ^
  -DBUILD_LIST=core,imgproc,imgcodecs,videoio,dnn,objdetect,wechat_qrcode ^
  -DBUILD_SHARED_LIBS=ON -DBUILD_opencv_world=OFF ^
  -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_DOCS=OFF ^
  -DBUILD_opencv_apps=OFF -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF -DBUILD_opencv_python2=OFF ^
  -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_CUDA=OFF -DWITH_OPENEXR=OFF -DWITH_ADE=OFF ^
  -DWITH_DSHOW=ON -DWITH_MSMF=ON || exit /b 1
cmake --build "%BLD%" --config Release || exit /b 1
cmake --install "%BLD%" --config Release || exit /b 1
echo.
echo OpenCV installed: %INST%

cmake_minimum_required(VERSION 3.28)
project(inspector C CXX)

# 이 PC/다른 PC 어디서나: 모든 의존성은 third_party 아래 상대 경로
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
add_compile_options("/utf-8")
add_compile_definitions(_CRT_SECURE_NO_WARNINGS)

set(TP "${CMAKE_CURRENT_SOURCE_DIR}/third_party")
set(BIN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/bin")

# --- ImGui / ImPlot / GLFW ---
set(IMGUI_DIR "${TP}/imgui")
set(IMPLOT_DIR "${IMGUI_DIR}/implot")
set(IMGUI_SOURCES
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_demo.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
    ${IMPLOT_DIR}/implot.cpp
    ${IMPLOT_DIR}/implot_items.cpp
    ${IMPLOT_DIR}/implot_demo.cpp
)
set(GLFW_LIB "${IMGUI_DIR}/examples/libs/glfw/lib-vc2010-64/glfw3.lib")

# --- SOEM (소스에서 빌드) ---
set(SOEM_BUILD_SAMPLES OFF CACHE BOOL "" FORCE)
add_subdirectory("${TP}/SOEM" soem_build)

# --- zlib + libxlsxwriter (rated와 동일 구성) ---
set(ZLIB_BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(ZLIB_BUILD_SHARED OFF CACHE BOOL "" FORCE)
set(ZLIB_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory("${TP}/zlib" zlib_build)
set(ZLIB_FOUND TRUE CACHE BOOL "ZLIB Found" FORCE)
set(ZLIB_INCLUDE_DIR "${TP}/zlib" "${CMAKE_CURRENT_BINARY_DIR}/zlib_build" CACHE STRING "ZLIB Include" FORCE)
set(ZLIB_INCLUDE_DIRS "${TP}/zlib" "${CMAKE_CURRENT_BINARY_DIR}/zlib_build" CACHE STRING "ZLIB Includes" FORCE)
# CMake 4.x FindZLIB 는 이 값을 파일 경로로 쓰므로 실제 산출물 경로를 준다
set(ZLIB_LIBRARY "${CMAKE_CURRENT_BINARY_DIR}/zlib_build/zs.lib" CACHE STRING "ZLIB Library" FORCE)
set(ZLIB_LIBRARIES "${ZLIB_LIBRARY}" CACHE STRING "ZLIB Libraries" FORCE)
add_subdirectory("${TP}/libxlsxwriter" libxlsxwriter_build)

# --- OpenCV (build_opencv.bat 로 third_party/opencv 에 설치) ---
file(GLOB_RECURSE _ocv_cfgs "${TP}/opencv/*/OpenCVModules.cmake")
if(_ocv_cfgs)
  list(GET _ocv_cfgs 0 _ocv_first)
  get_filename_component(OpenCV_DIR "${_ocv_first}" DIRECTORY)
endif()
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio wechat_qrcode)
message(STATUS "OpenCV ${OpenCV_VERSION} : ${OpenCV_DIR}")

# --- inspector ---
add_executable(inspector src/main.cpp src/qr_module.cpp ${IMGUI_SOURCES})
target_include_directories(inspector PRIVATE
    src ${IMGUI_DIR} ${IMGUI_DIR}/backends ${IMGUI_DIR}/examples/libs/glfw/include ${IMPLOT_DIR}
    "${TP}/libxlsxwriter/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(inspector PRIVATE
    soem xlsxwriter zlibstatic ${OpenCV_LIBS} "${GLFW_LIB}" opengl32 ws2_32 winmm)
set_target_properties(inspector PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${BIN_DIR}"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${BIN_DIR}")

# --- 버전별 보존: bin\inspector_v<버전>.exe + versions\v<버전>\ (소스 스냅샷) ---
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/version.h")
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/src/version.h" _ver_line REGEX "^#define INSPECTOR_VERSION ")
string(REGEX REPLACE ".*\"([^\"]+)\".*" "\\1" INSPECTOR_VERSION "${_ver_line}")
message(STATUS "Inspector version ${INSPECTOR_VERSION}")
set(VER_SNAP "${CMAKE_CURRENT_SOURCE_DIR}/versions/v${INSPECTOR_VERSION}")
add_custom_command(TARGET inspector POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy "$<TARGET_FILE:inspector>" "${BIN_DIR}/inspector_v${INSPECTOR_VERSION}.exe"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${VER_SNAP}"
    COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/src" "${VER_SNAP}/src"
    COMMAND ${CMAKE_COMMAND} -E copy "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt" "${CMAKE_CURRENT_SOURCE_DIR}/README.txt" "${VER_SNAP}"
    COMMENT "Saved bin/inspector_v${INSPECTOR_VERSION}.exe and versions/v${INSPECTOR_VERSION}")

# QR 인식 자가진단 도구 (콘솔)
add_executable(qr_selftest src/qr_selftest.cpp)
target_include_directories(qr_selftest PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(qr_selftest PRIVATE ${OpenCV_LIBS} opencv_imgcodecs)
set_target_properties(qr_selftest PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${BIN_DIR}" RUNTIME_OUTPUT_DIRECTORY_RELEASE "${BIN_DIR}")

# 실행에 필요한 OpenCV DLL, 모델 파일을 bin 으로 복사
file(GLOB_RECURSE OCV_DLLS "${TP}/opencv/opencv_*.dll")
list(FILTER OCV_DLLS EXCLUDE REGEX "[0-9]d\\.dll$")   # 디버그 DLL 제외
if(NOT OCV_DLLS)
  message(FATAL_ERROR "OpenCV DLL not found under ${TP}/opencv - run build_opencv.bat")
endif()
add_custom_command(TARGET inspector POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${BIN_DIR}/models"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${OCV_DLLS} "${BIN_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/models/detect_2021nov.prototxt"
        "${CMAKE_CURRENT_SOURCE_DIR}/models/detect_2021nov.caffemodel"
        "${CMAKE_CURRENT_SOURCE_DIR}/models/sr_2021nov.prototxt"
        "${CMAKE_CURRENT_SOURCE_DIR}/models/sr_2021nov.caffemodel"
        "${BIN_DIR}/models")

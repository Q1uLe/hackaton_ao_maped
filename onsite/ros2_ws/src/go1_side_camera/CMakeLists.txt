cmake_minimum_required(VERSION 3.5)
project(go1_side_camera)

# rclcpp (Humble) needs C++17 headers; the code itself stays C++14-compatible (GCC 7 on the Nano).
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

option(WITH_UNITREE_SDK "Link the vendor UnitreeCameraSDK (needs OpenCV 4.1.1). OFF = test_pattern only" ON)
set(UNITREE_CAMERA_SDK_DIR "/opt/UnitreecameraSDK" CACHE PATH "UnitreeCameraSDK root (include/, lib/<arch>/)")
set(OPENCV_PREFIX "/opt/opencv-4.1.1" CACHE PATH "OpenCV 4.1.1 install prefix (must match the SDK static libs)")
option(ALLOW_ANY_OPENCV "DEV ONLY: with the SDK, accept a system OpenCV that is not 4.1.1 (the node will crash at runtime on a real camera)" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# ---- OpenCV -----------------------------------------------------------------
# No cv_bridge anywhere: its config would pull the system OpenCV next to the SDK's 4.1.1.
if(WITH_UNITREE_SDK)
  set(_ocv_components core imgproc imgcodecs videoio calib3d highgui)
  if(ALLOW_ANY_OPENCV)
    find_package(OpenCV REQUIRED COMPONENTS ${_ocv_components})
  else()
    unset(_ocv_cfg_dir CACHE)
    find_path(_ocv_cfg_dir OpenCVConfig.cmake
      PATHS ${OPENCV_PREFIX}
      PATH_SUFFIXES lib/cmake/opencv4 share/OpenCV lib/cmake/opencv share/opencv4 cmake
      NO_DEFAULT_PATH)
    if(NOT _ocv_cfg_dir)
      message(FATAL_ERROR
        "OpenCV 4.1.1 not found under OPENCV_PREFIX='${OPENCV_PREFIX}' (OpenCVConfig.cmake missing). "
        "The SDK static libs are ABI-bound to 4.1.1. Pass -DOPENCV_PREFIX=<prefix>, or build with "
        "-DWITH_UNITREE_SDK=OFF (test pattern only).")
    endif()
    set(OpenCV_DIR ${_ocv_cfg_dir} CACHE PATH "" FORCE)
    find_package(OpenCV 4.1.1 EXACT REQUIRED COMPONENTS ${_ocv_components})
  endif()
else()
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
endif()
message(STATUS "go1_side_camera: OpenCV ${OpenCV_VERSION} (${OpenCV_DIR}), WITH_UNITREE_SDK=${WITH_UNITREE_SDK}")

# ---- SDK --------------------------------------------------------------------
if(WITH_UNITREE_SDK)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(_sdk_arch arm64)
  else()
    set(_sdk_arch amd64)
  endif()
  find_path(UNITREE_SDK_INCLUDE_DIR UnitreeCameraSDK.hpp PATHS ${UNITREE_CAMERA_SDK_DIR}/include NO_DEFAULT_PATH)
  find_library(UNITREE_CAMERA_LIB unitree_camera PATHS ${UNITREE_CAMERA_SDK_DIR}/lib/${_sdk_arch} NO_DEFAULT_PATH)
  find_library(UNITREE_V4L2_LIB tstc_V4L2_xu_camera PATHS ${UNITREE_CAMERA_SDK_DIR}/lib/${_sdk_arch} NO_DEFAULT_PATH)
  find_library(UNITREE_LOG_LIB systemlog PATHS ${UNITREE_CAMERA_SDK_DIR}/lib/${_sdk_arch} NO_DEFAULT_PATH)
  if(NOT UNITREE_SDK_INCLUDE_DIR OR NOT UNITREE_CAMERA_LIB OR NOT UNITREE_V4L2_LIB OR NOT UNITREE_LOG_LIB)
    message(FATAL_ERROR
      "UnitreeCameraSDK not found under '${UNITREE_CAMERA_SDK_DIR}' (arch ${_sdk_arch}): need include/UnitreeCameraSDK.hpp "
      "and lib/${_sdk_arch}/{libunitree_camera,libtstc_V4L2_xu_camera,libsystemlog}.a. "
      "Pass -DUNITREE_CAMERA_SDK_DIR=... or -DWITH_UNITREE_SDK=OFF.")
  endif()
  find_package(Threads REQUIRED)
endif()

# ---- core library (no ROS, no SDK) -------------------------------------------
add_library(go1_side_camera_core STATIC
  src/frame_utils.cpp
  src/test_pattern_source.cpp
  src/sdk_source.cpp)
target_include_directories(go1_side_camera_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_include_directories(go1_side_camera_core SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
set_target_properties(go1_side_camera_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(WITH_UNITREE_SDK)
  target_compile_definitions(go1_side_camera_core PUBLIC WITH_UNITREE_SDK=1)
  target_include_directories(go1_side_camera_core SYSTEM PUBLIC ${UNITREE_SDK_INCLUDE_DIR})
  # Static SDK libs reference OpenCV symbols: OpenCV must come AFTER them on the link line.
  target_link_libraries(go1_side_camera_core PUBLIC
    ${UNITREE_CAMERA_LIB} ${UNITREE_V4L2_LIB} ${UNITREE_LOG_LIB} udev ${OpenCV_LIBS} Threads::Threads)
else()
  target_link_libraries(go1_side_camera_core PUBLIC ${OpenCV_LIBS})
endif()

# ---- node ---------------------------------------------------------------------
add_executable(side_camera_node src/side_camera_node.cpp)
target_link_libraries(side_camera_node go1_side_camera_core)
ament_target_dependencies(side_camera_node rclcpp sensor_msgs)

set(_install_targets side_camera_node)

if(WITH_UNITREE_SDK)
  add_executable(probe_camera src/probe_camera.cpp)
  target_link_libraries(probe_camera go1_side_camera_core)
  list(APPEND _install_targets probe_camera)
  # /opt/opencv-4.1.1/lib is not on the default linker path: embed it (same as the vendor reference driver).
  if(NOT ALLOW_ANY_OPENCV)
    set_target_properties(side_camera_node probe_camera PROPERTIES
      BUILD_RPATH "${OPENCV_PREFIX}/lib" INSTALL_RPATH "${OPENCV_PREFIX}/lib")
  endif()
endif()

install(TARGETS ${_install_targets} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_stream.py scripts/view_stream.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frame_utils test/test_frame_utils.cpp)
  target_link_libraries(test_frame_utils go1_side_camera_core)
endif()

ament_package()

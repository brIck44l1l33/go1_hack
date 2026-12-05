cmake_minimum_required(VERSION 3.16)
project(go1_cameras)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

option(GO1_CAMERA_CHECK_OPENCV
  "Build physical camera driver with vendor SDK" OFF)

set(UNITREE_SDK_ROOT "/opt/UnitreecameraSDK"
  CACHE PATH "Official SDK root")

if(GO1_CAMERA_CHECK_OPENCV)

  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(builtin_interfaces REQUIRED)
  find_package(Threads REQUIRED)

  find_package(OpenCV 4.1.1 EXACT REQUIRED COMPONENTS
    core imgproc imgcodecs videoio highgui calib3d)

  if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
    set(SDK_ARCH arm64)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64)$")
    set(SDK_ARCH amd64)
  else()
    message(FATAL_ERROR "Unsupported architecture")
  endif()

  set(SDK_LIBDIR "${UNITREE_SDK_ROOT}/lib/${SDK_ARCH}")

  foreach(LIB unitree_camera tstc_V4L2_xu_camera systemlog)
    find_library(SDK_${LIB} NAMES ${LIB}
      PATHS "${SDK_LIBDIR}" NO_DEFAULT_PATH)

    if(NOT SDK_${LIB})
      message(FATAL_ERROR "Missing SDK library: ${LIB}")
    endif()
  endforeach()

  find_library(UDEV_LIB NAMES udev)

  if(NOT UDEV_LIB)
    message(FATAL_ERROR "Missing libudev")
  endif()

  add_executable(camera_node src/camera_node.cpp)

  ament_target_dependencies(camera_node
    rclcpp sensor_msgs builtin_interfaces)

  target_compile_definitions(camera_node PRIVATE
    WITH_UNITREE_SDK OPENCV_VERSION_4)

  target_include_directories(camera_node PRIVATE
    ${OpenCV_INCLUDE_DIRS}
    "${UNITREE_SDK_ROOT}/include")

  target_link_libraries(camera_node
    ${SDK_unitree_camera}
    ${SDK_tstc_V4L2_xu_camera}
    ${SDK_systemlog}
    ${UDEV_LIB}
    Threads::Threads
    ${OpenCV_LIBS})

  target_compile_options(camera_node PRIVATE
    -Wall -Wextra -Wpedantic)

  install(TARGETS camera_node
    DESTINATION lib/${PROJECT_NAME})

endif()

install(DIRECTORY include/ DESTINATION include)

install(DIRECTORY launch config tests
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/smoke_test.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_package()

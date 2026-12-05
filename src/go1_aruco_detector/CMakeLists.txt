cmake_minimum_required(VERSION 3.8)
project(go1_aruco_detector)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(go1_interfaces REQUIRED)

find_package(OpenCV 4.5 REQUIRED COMPONENTS
  core
  imgproc
  imgcodecs
  aruco
)

add_executable(aruco_detector src/detector_node.cpp)

ament_target_dependencies(aruco_detector
  rclcpp
  sensor_msgs
  go1_interfaces
)

target_include_directories(aruco_detector PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(aruco_detector
  ${OpenCV_LIBS}
)

target_compile_options(aruco_detector PRIVATE
  -Wall -Wextra -Wpedantic
)

install(TARGETS aruco_detector
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()

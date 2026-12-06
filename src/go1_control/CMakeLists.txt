cmake_minimum_required(VERSION 3.18)  # Development.Embed
project(go1_control LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter Development.Embed)
find_package(pybind11 CONFIG REQUIRED)

# --- ONNX Runtime (C++ API) -------------------------------------------------
# Либо пакет с CMake-конфигом, либо распакованный релиз Microsoft в ONNXRUNTIME_ROOT
# (include/onnxruntime_cxx_api.h, lib/libonnxruntime.so).
set(ONNXRUNTIME_ROOT "/opt/onnxruntime" CACHE PATH "ONNX Runtime install prefix")
find_package(onnxruntime CONFIG QUIET)
if(NOT TARGET onnxruntime::onnxruntime)
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
    HINTS ${ONNXRUNTIME_ROOT}/include
    PATH_SUFFIXES onnxruntime onnxruntime/core/session)
  find_library(ONNXRUNTIME_LIBRARY onnxruntime HINTS ${ONNXRUNTIME_ROOT}/lib)
  if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
    message(FATAL_ERROR "ONNX Runtime not found: set -DONNXRUNTIME_ROOT=<prefix>")
  endif()
  add_library(onnxruntime::onnxruntime SHARED IMPORTED)
  set_target_properties(onnxruntime::onnxruntime PROPERTIES
    IMPORTED_LOCATION ${ONNXRUNTIME_LIBRARY}
    INTERFACE_INCLUDE_DIRECTORIES ${ONNXRUNTIME_INCLUDE_DIR})
else()
  # Некоторые сборки кладут заголовки в include/onnxruntime/core/session.
  get_target_property(_ort_inc onnxruntime::onnxruntime INTERFACE_INCLUDE_DIRECTORIES)
  foreach(_dir ${_ort_inc})
    foreach(_sub onnxruntime/core/session core/session)
      if(EXISTS ${_dir}/${_sub}/onnxruntime_cxx_api.h)
        set_property(TARGET onnxruntime::onnxruntime APPEND PROPERTY
          INTERFACE_INCLUDE_DIRECTORIES ${_dir}/${_sub})
      endif()
    endforeach()
  endforeach()
endif()

if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

# --- Ядро: конфиг, наблюдения, ONNX, автомат состояний (без ROS и Python) -----
add_library(go1_control_core STATIC
  src/policy_config.cpp
  src/policy.cpp
  src/controller.cpp
  src/remote.cpp)
target_include_directories(go1_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(go1_control_core PUBLIC onnxruntime::onnxruntime ${YAML_CPP_TARGET})
set_target_properties(go1_control_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- Обёртка форка free-dog-unitree-safety (встроенный CPython) ---------------
add_library(go1_control_freedog STATIC src/free_dog_client.cpp)
target_include_directories(go1_control_freedog PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(go1_control_freedog PUBLIC pybind11::embed)
set_target_properties(go1_control_freedog PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- ROS 2 узел ----------------------------------------------------------------
add_executable(go1_control_node src/go1_control_node.cpp)
target_link_libraries(go1_control_node go1_control_core go1_control_freedog)
ament_target_dependencies(go1_control_node rclcpp geometry_msgs sensor_msgs std_msgs std_srvs)

# --- Офлайн-прогон политики: сверка с Python-реализацией и записями -----------
add_executable(go1_policy_replay tools/policy_replay.cpp)
target_link_libraries(go1_policy_replay go1_control_core)

install(TARGETS go1_control_node go1_policy_replay DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch models DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/fake_mcu.py tools/policy_parity.py tools/sim2sim_mujoco.py
  scripts/go1_teleop.py scripts/go1_sensor_check.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_go1_control test/test_go1_control.cpp)
  if(TARGET test_go1_control)
    target_link_libraries(test_go1_control go1_control_core)
    target_compile_definitions(test_go1_control PRIVATE
      GO1_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/models")
  endif()
endif()

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/command_gate
  DESTINATION lib/${PROJECT_NAME})

ament_package()

cmake_minimum_required(VERSION 3.20)
project(sim2servo VERSION 0.0.3 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" OR APPLE)
  set(_serial_default ON)
else()
  set(_serial_default OFF)
endif()

option(SIM2SERVO_WITH_MUJOCO "Build MujocoBus and MuJoCo export (needs MuJoCo)" ON)
option(SIM2SERVO_WITH_ONNX "Build the ONNX Runtime policy" ON)
option(SIM2SERVO_WITH_FEETECH "Build FeetechBus on Feetech's FTServo_Linux SDK (Linux and macOS)" ${_serial_default})
option(SIM2SERVO_WITH_DYNAMIXEL "Build DynamixelBus on ROBOTIS' DynamixelSDK (Linux and macOS)" ${_serial_default})
option(SIM2SERVO_BUILD_TESTS "Build the C++ tests" ${PROJECT_IS_TOP_LEVEL})
option(SIM2SERVO_BUILD_PYTHON "Build the Python extension" OFF)
option(SIM2SERVO_WERROR "Treat compiler warnings as errors" OFF)

include(cmake/Warnings.cmake)
include(cmake/Dependencies.cmake)

add_subdirectory(core)

if(SIM2SERVO_BUILD_TESTS)
  add_subdirectory(examples/open_duck)
  enable_testing()
  add_subdirectory(tests)
endif()

if(SIM2SERVO_BUILD_PYTHON)
  add_subdirectory(python)
endif()

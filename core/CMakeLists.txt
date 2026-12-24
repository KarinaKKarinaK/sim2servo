add_library(sim2servo_core
  src/clock.cpp
  src/config.cpp
  src/delay.cpp
  src/firmware.cpp
  src/log.cpp
  src/loop.cpp
  src/policy.cpp
  src/probe.cpp
  src/realtime.cpp
  src/robot.cpp
  src/serial_latency.cpp
  src/mujoco_snippet.cpp)
add_library(sim2servo::core ALIAS sim2servo_core)
target_include_directories(sim2servo_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(sim2servo_core PRIVATE yaml-cpp::yaml-cpp)
target_compile_features(sim2servo_core PUBLIC cxx_std_17)
sim2servo_set_warnings(sim2servo_core)

if(SIM2SERVO_WITH_MUJOCO)
  target_sources(sim2servo_core PRIVATE src/mujoco_bus.cpp src/mujoco_export.cpp)
  target_link_libraries(sim2servo_core PUBLIC mujoco::mujoco)
  target_compile_definitions(sim2servo_core PUBLIC SIM2SERVO_HAS_MUJOCO=1)
endif()

if(SIM2SERVO_WITH_ONNX)
  target_sources(sim2servo_core PRIVATE src/onnx_policy.cpp)
  target_link_libraries(sim2servo_core PUBLIC onnxruntime::onnxruntime)
  target_compile_definitions(sim2servo_core PUBLIC SIM2SERVO_HAS_ONNX=1)
endif()

if(SIM2SERVO_WITH_FEETECH)
  target_sources(sim2servo_core PRIVATE src/feetech_bus.cpp)
  target_link_libraries(sim2servo_core PRIVATE ftservo)
  target_compile_definitions(sim2servo_core PUBLIC SIM2SERVO_HAS_FEETECH=1)
endif()

if(SIM2SERVO_WITH_DYNAMIXEL)
  target_sources(sim2servo_core PRIVATE src/dynamixel_bus.cpp)
  target_link_libraries(sim2servo_core PRIVATE dynamixel_sdk)
  target_compile_definitions(sim2servo_core PUBLIC SIM2SERVO_HAS_DYNAMIXEL=1)
endif()

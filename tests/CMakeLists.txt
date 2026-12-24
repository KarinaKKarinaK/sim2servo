add_executable(sim2servo_tests
  test_config.cpp
  alloc_counter.cpp
  test_delay.cpp
  test_firmware.cpp
  test_loop.cpp
  test_policy.cpp
  test_snippet.cpp
  test_units.cpp)
if(SIM2SERVO_WITH_MUJOCO)
  target_sources(sim2servo_tests PRIVATE test_mujoco.cpp)
endif()
if(SIM2SERVO_WITH_FEETECH)
  target_sources(sim2servo_tests PRIVATE test_feetech.cpp)
  # The SDK library comes through sim2servo::core; linking it again makes macOS ld warn.
  target_include_directories(sim2servo_tests SYSTEM PRIVATE
    $<TARGET_PROPERTY:ftservo,INTERFACE_INCLUDE_DIRECTORIES>)
endif()
if(SIM2SERVO_WITH_DYNAMIXEL)
  target_sources(sim2servo_tests PRIVATE test_dynamixel.cpp)
  # The SDK library comes through sim2servo::core; linking it again makes macOS ld warn.
  target_include_directories(sim2servo_tests SYSTEM PRIVATE
    $<TARGET_PROPERTY:dynamixel_sdk,INTERFACE_INCLUDE_DIRECTORIES>)
endif()
target_sources(sim2servo_tests PRIVATE test_open_duck.cpp)
target_link_libraries(sim2servo_tests PRIVATE sim2servo_open_duck)
if(SIM2SERVO_WITH_MUJOCO AND SIM2SERVO_WITH_ONNX)
  target_compile_definitions(sim2servo_tests PRIVATE SIM2SERVO_OPEN_DUCK_WALK)
endif()
target_link_libraries(sim2servo_tests PRIVATE sim2servo::core Catch2::Catch2WithMain)
target_compile_definitions(sim2servo_tests PRIVATE SIM2SERVO_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
sim2servo_set_warnings(sim2servo_tests)
sim2servo_fix_mujoco_install_name(sim2servo_tests)

include(Catch)
catch_discover_tests(sim2servo_tests DISCOVERY_MODE PRE_TEST)

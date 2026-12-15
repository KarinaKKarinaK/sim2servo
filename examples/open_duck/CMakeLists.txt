# Open Duck Mini v2 walking in MuJoCo. The model and policy are downloaded by fetch.py.
add_library(sim2servo_open_duck STATIC open_duck_controller.cpp)
target_include_directories(sim2servo_open_duck PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(sim2servo_open_duck PUBLIC sim2servo::core)
sim2servo_set_warnings(sim2servo_open_duck)

if(SIM2SERVO_WITH_MUJOCO AND SIM2SERVO_WITH_ONNX)
  target_sources(sim2servo_open_duck PRIVATE walk_check.cpp)
  add_executable(open_duck_walk walk.cpp)
  target_link_libraries(open_duck_walk PRIVATE sim2servo_open_duck)
  target_compile_definitions(open_duck_walk PRIVATE SIM2SERVO_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  sim2servo_set_warnings(open_duck_walk)
  sim2servo_fix_mujoco_install_name(open_duck_walk)
endif()

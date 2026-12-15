cmake_minimum_required(VERSION 3.20)
project(sim2servo_ros LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# The sim2servo core is a plain CMake project two levels up. It builds without ROS; this package
# links it as a static library and installs the shared libraries it needs (MuJoCo, ONNX Runtime).
get_filename_component(SIM2SERVO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(SIM2SERVO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SIM2SERVO_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
add_subdirectory(${SIM2SERVO_ROOT} sim2servo EXCLUDE_FROM_ALL)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(sim2servo_ros SHARED
  src/sim2servo_system.cpp
  src/policy_controller.cpp
  src/tick_logger.cpp)
target_include_directories(sim2servo_ros PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(sim2servo_ros PRIVATE
  sim2servo::core
  ament_index_cpp::ament_index_cpp
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)
target_compile_options(sim2servo_ros PRIVATE -Wall -Wextra)
# MuJoCo and ONNX Runtime are installed next to the plugin.
set_target_properties(sim2servo_ros PROPERTIES INSTALL_RPATH "$ORIGIN")

pluginlib_export_plugin_description_file(hardware_interface sim2servo_hardware.xml)
pluginlib_export_plugin_description_file(controller_interface sim2servo_controllers.xml)

install(TARGETS sim2servo_ros LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(DIRECTORY ${SIM2SERVO_ROOT}/robots DESTINATION share/${PROJECT_NAME})
install(FILES ${SIM2SERVO_ROOT}/examples/beam/beam.onnx DESTINATION share/${PROJECT_NAME}/examples/beam)

foreach(_lib mujoco::mujoco onnxruntime::onnxruntime)
  if(TARGET ${_lib})
    get_target_property(_path ${_lib} IMPORTED_LOCATION)
    get_filename_component(_dir ${_path} DIRECTORY)
    get_filename_component(_name ${_path} NAME)
    string(REGEX REPLACE "\\.so.*$" ".so" _stem ${_name})
    file(GLOB _files "${_dir}/${_stem}*")
    install(FILES ${_files} DESTINATION lib)
  endif()
endforeach()

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_so101_sim.py TIMEOUT 180)
endif()

ament_export_libraries(sim2servo_ros)
ament_package()

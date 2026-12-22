find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)
execute_process(
  COMMAND "${Python_EXECUTABLE}" -m nanobind --cmake_dir
  OUTPUT_STRIP_TRAILING_WHITESPACE OUTPUT_VARIABLE nanobind_ROOT)
find_package(nanobind CONFIG REQUIRED)

nanobind_add_module(_core NB_STATIC src/bindings.cpp)
target_link_libraries(_core PRIVATE sim2servo::core)
sim2servo_set_warnings(_core)
sim2servo_fix_mujoco_install_name(_core)

# Installed layout: site-packages/sim2servo/_core.* next to libonnxruntime (onnxruntime.dll on
# Windows), and site-packages/mujoco/libmujoco.* (mujoco.dll) from the mujoco wheel, same pinned
# version. Windows has no rpath; sim2servo/__init__.py adds the mujoco directory to the DLL search.
if(APPLE)
  set(_origin "@loader_path")
else()
  set(_origin "$ORIGIN")
endif()
set_target_properties(_core PROPERTIES INSTALL_RPATH "${_origin};${_origin}/../mujoco")

install(TARGETS _core LIBRARY DESTINATION sim2servo)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/robots/ DESTINATION sim2servo/robots)
if(SIM2SERVO_WITH_ONNX)
  if(APPLE OR WIN32)
    install(FILES ${SIM2SERVO_ORT_LIBRARY} DESTINATION sim2servo)
  else()
    install(FILES ${SIM2SERVO_ORT_LIBRARY} DESTINATION sim2servo RENAME libonnxruntime.so.1)
  endif()
endif()

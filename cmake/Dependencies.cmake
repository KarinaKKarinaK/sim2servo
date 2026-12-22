# Third-party dependencies. Every download is pinned by version and SHA256.
include(FetchContent)

# yaml-cpp 0.8.0 declares cmake_minimum_required(3.4), which CMake 4 rejects without this.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_CONTRIB OFF CACHE BOOL "" FORCE)
set(YAML_CPP_INSTALL OFF CACHE BOOL "" FORCE)
set(YAML_CPP_FORMAT_SOURCE OFF CACHE BOOL "" FORCE)
set(YAML_BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
FetchContent_Declare(yaml-cpp
  URL https://github.com/jbeder/yaml-cpp/archive/refs/tags/0.8.0.tar.gz
  URL_HASH SHA256=fbe74bbdcee21d656715688706da3c8becfd946d92cd44705cc6098bb23b3a16
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(yaml-cpp)
# yaml-cpp 0.8.0 relies on <cstdint> arriving through other headers, which GCC 13 and newer no longer do.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(yaml-cpp PRIVATE -include cstdint)
endif()
unset(CMAKE_POLICY_VERSION_MINIMUM)

# ONNX Runtime: official prebuilt release.
if(SIM2SERVO_WITH_ONNX)
  set(SIM2SERVO_ORT_VERSION 1.23.2)
  set(_ort_ext tgz)
  if(WIN32 AND CMAKE_SYSTEM_PROCESSOR MATCHES "AMD64|x86_64")
    set(_ort_platform win-x64)
    set(_ort_ext zip)
    set(_ort_sha 0b38df9af21834e41e73d602d90db5cb06dbd1ca618948b8f1d66d607ac9f3cd)
  elseif(APPLE AND CMAKE_SYSTEM_PROCESSOR MATCHES "arm64|aarch64")
    set(_ort_platform osx-arm64)
    set(_ort_sha b4d513ab2b26f088c66891dbbc1408166708773d7cc4163de7bdca0e9bbb7856)
  elseif(APPLE)
    set(_ort_platform osx-x86_64)
    set(_ort_sha d10359e16347b57d9959f7e80a225a5b4a66ed7d7e007274a15cae86836485a6)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(_ort_platform linux-aarch64)
    set(_ort_sha 7c63c73560ed76b1fac6cff8204ffe34fe180e70d6582b5332ec094810241e5c)
  elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(_ort_platform linux-x64)
    set(_ort_sha 1fa4dcaef22f6f7d5cd81b28c2800414350c10116f5fdd46a2160082551c5f9b)
  else()
    message(FATAL_ERROR "No ONNX Runtime binary configured for this platform; set SIM2SERVO_WITH_ONNX=OFF")
  endif()
  set(_ort_name onnxruntime-${_ort_platform}-${SIM2SERVO_ORT_VERSION})
  FetchContent_Declare(onnxruntime
    URL https://github.com/microsoft/onnxruntime/releases/download/v${SIM2SERVO_ORT_VERSION}/${_ort_name}.${_ort_ext}
    URL_HASH SHA256=${_ort_sha}
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  FetchContent_MakeAvailable(onnxruntime)
  if(APPLE)
    set(SIM2SERVO_ORT_LIBRARY ${onnxruntime_SOURCE_DIR}/lib/libonnxruntime.${SIM2SERVO_ORT_VERSION}.dylib)
  elseif(WIN32)
    set(SIM2SERVO_ORT_LIBRARY ${onnxruntime_SOURCE_DIR}/lib/onnxruntime.dll)
  else()
    set(SIM2SERVO_ORT_LIBRARY ${onnxruntime_SOURCE_DIR}/lib/libonnxruntime.so.${SIM2SERVO_ORT_VERSION})
  endif()
  add_library(onnxruntime::onnxruntime SHARED IMPORTED GLOBAL)
  set_target_properties(onnxruntime::onnxruntime PROPERTIES
    IMPORTED_LOCATION ${SIM2SERVO_ORT_LIBRARY}
    INTERFACE_INCLUDE_DIRECTORIES ${onnxruntime_SOURCE_DIR}/include)
  if(WIN32)
    set_target_properties(onnxruntime::onnxruntime PROPERTIES
      IMPORTED_IMPLIB ${onnxruntime_SOURCE_DIR}/lib/onnxruntime.lib)
  endif()
endif()

# MuJoCo: the library and headers shipped in the `mujoco` Python wheel, or MUJOCO_DIR.
if(SIM2SERVO_WITH_MUJOCO)
  set(SIM2SERVO_MUJOCO_VERSION 4.1.0)
  set(MUJOCO_DIR "" CACHE PATH "Directory with libmujoco and include/mujoco (default: the mujoco Python package)")
  if(NOT MUJOCO_DIR)
    find_package(Python 3.9 REQUIRED COMPONENTS Interpreter)
    execute_process(
      COMMAND ${Python_EXECUTABLE} -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
      OUTPUT_VARIABLE _mujoco_dir OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _mujoco_rc)
    if(NOT _mujoco_rc EQUAL 0)
      message(FATAL_ERROR "MuJoCo not found. Run `pip install mujoco==4.1.0`, set MUJOCO_DIR, "
                          "or configure with -DSIM2SERVO_WITH_MUJOCO=OFF.")
    endif()
    set(MUJOCO_DIR ${_mujoco_dir} CACHE PATH "" FORCE)
  endif()
  file(GLOB _mujoco_libs "${MUJOCO_DIR}/libmujoco.so.*" "${MUJOCO_DIR}/libmujoco.*.dylib"
       "${MUJOCO_DIR}/mujoco.dll")
  if(NOT _mujoco_libs OR NOT EXISTS "${MUJOCO_DIR}/include/mujoco/mujoco.h")
    message(FATAL_ERROR "No libmujoco and include/mujoco/mujoco.h in ${MUJOCO_DIR}")
  endif()
  list(GET _mujoco_libs 0 SIM2SERVO_MUJOCO_LIBRARY)
  get_filename_component(SIM2SERVO_MUJOCO_LIBNAME ${SIM2SERVO_MUJOCO_LIBRARY} NAME)
  message(STATUS "MuJoCo: ${SIM2SERVO_MUJOCO_LIBRARY}")
  add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION ${SIM2SERVO_MUJOCO_LIBRARY}
    INTERFACE_INCLUDE_DIRECTORIES ${MUJOCO_DIR}/include)
  # The Windows wheel ships mujoco.dll without an import library. The MuJoCo release zip of the same
  # version has lib/mujoco.lib, which names mujoco.dll and imports every symbol by name; the wheel's
  # DLL exports the same 843 symbols, so the extension links against it and loads the wheel's DLL.
  if(WIN32)
    if(NOT CMAKE_SYSTEM_PROCESSOR MATCHES "AMD64|x86_64")
      message(FATAL_ERROR "No MuJoCo import library configured for Windows ${CMAKE_SYSTEM_PROCESSOR}")
    endif()
    FetchContent_Declare(mujoco_release
      URL https://github.com/google-deepmind/mujoco/releases/download/${SIM2SERVO_MUJOCO_VERSION}/mujoco-${SIM2SERVO_MUJOCO_VERSION}-windows-x86_64.zip
      URL_HASH SHA256=1c5c6ec5da048e242082ea794e92fc52fe4bb0e90f4cf474407b233edc52e748
      DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(mujoco_release)
    if(NOT EXISTS "${mujoco_release_SOURCE_DIR}/lib/mujoco.lib")
      message(FATAL_ERROR "No lib/mujoco.lib in ${mujoco_release_SOURCE_DIR}")
    endif()
    set_target_properties(mujoco::mujoco PROPERTIES
      IMPORTED_IMPLIB ${mujoco_release_SOURCE_DIR}/lib/mujoco.lib)
  endif()
endif()

# The macOS wheel's libmujoco has the install name @rpath/mujoco.framework/..., a path that only
# exists inside the framework build. Point executables and modules at the plain file instead.
function(sim2servo_fix_mujoco_install_name target)
  if(APPLE AND SIM2SERVO_WITH_MUJOCO)
    execute_process(COMMAND otool -D ${SIM2SERVO_MUJOCO_LIBRARY} OUTPUT_VARIABLE _out)
    string(REGEX MATCH "@rpath/[^\n]+" _install_name "${_out}")
    if(_install_name AND NOT _install_name STREQUAL "@rpath/${SIM2SERVO_MUJOCO_LIBNAME}")
      add_custom_command(TARGET ${target} POST_BUILD
        COMMAND install_name_tool -change ${_install_name} @rpath/${SIM2SERVO_MUJOCO_LIBNAME}
                $<TARGET_FILE:${target}>
        VERBATIM)
    endif()
  endif()
endfunction()

# Feetech FTServo_Linux SDK (MIT). Its own CMakeLists needs CMake 2.8, so build the sources here.
# The sources are used as fetched, with no patch. On macOS, SCSerial.cpp names B500000 and B1000000,
# which macOS termios lacks; they are defined to their numeric rate (a macOS termios speed is the
# rate itself) only so the file compiles. FeetechBus does not call SCSerial::begin on macOS; it
# opens the port with open_serial_macos (core/src/serial_latency.cpp), which sets 1 Mbaud through
# IOSSIOSPEED.
if(SIM2SERVO_WITH_FEETECH)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" AND NOT APPLE)
    message(FATAL_ERROR "FeetechBus is built for Linux and macOS; set SIM2SERVO_WITH_FEETECH=OFF")
  endif()
  FetchContent_Declare(ftservo
    URL https://github.com/ftservo/FTServo_Linux/archive/06fd3356dbd7bccd886b5a70d7ae0fccc6c76d38.tar.gz
    URL_HASH SHA256=97343b1180c5456e236cccc1b7047be99dbef34cd07cf8a458b1c1b56741b5be
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR no-cmake)
  FetchContent_MakeAvailable(ftservo)
  add_library(ftservo STATIC
    ${ftservo_SOURCE_DIR}/src/SCS.cpp
    ${ftservo_SOURCE_DIR}/src/SCSerial.cpp
    ${ftservo_SOURCE_DIR}/src/SMS_STS.cpp)
  target_include_directories(ftservo SYSTEM PUBLIC ${ftservo_SOURCE_DIR}/src)
  target_compile_options(ftservo PRIVATE -w)
  if(APPLE)
    target_compile_definitions(ftservo PRIVATE B500000=500000 B1000000=1000000)
  endif()
endif()

# ROBOTIS DynamixelSDK 4.1.0 (Apache-2.0), C++ part. Its CMakeLists builds and installs a shared
# library, so build the sources used here instead.
if(SIM2SERVO_WITH_DYNAMIXEL)
  FetchContent_Declare(dynamixel_sdk
    URL https://github.com/ROBOTIS-GIT/DynamixelSDK/archive/f838bc90f72fcf5b9c279432d6e12fc24969daa8.tar.gz
    URL_HASH SHA256=ae9ef13582a24b7c78686673890bcdec092acf1b1c14b8292e91d170c6b876dc
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR no-cmake)
  FetchContent_MakeAvailable(dynamixel_sdk)
  set(_dxl_src ${dynamixel_sdk_SOURCE_DIR}/c++/src/dynamixel_sdk)
  add_library(dynamixel_sdk STATIC
    ${_dxl_src}/group_handler.cpp
    ${_dxl_src}/group_sync_read.cpp
    ${_dxl_src}/group_sync_write.cpp
    ${_dxl_src}/packet_handler.cpp
    ${_dxl_src}/port_handler.cpp
    ${_dxl_src}/protocol1_packet_handler.cpp
    ${_dxl_src}/protocol2_packet_handler.cpp)
  if(APPLE)
    target_sources(dynamixel_sdk PRIVATE ${_dxl_src}/port_handler_mac.cpp)
  elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_sources(dynamixel_sdk PRIVATE ${_dxl_src}/port_handler_linux.cpp)
  else()
    message(FATAL_ERROR "DynamixelBus is built for Linux and macOS; set SIM2SERVO_WITH_DYNAMIXEL=OFF")
  endif()
  target_include_directories(dynamixel_sdk SYSTEM PUBLIC
    ${dynamixel_sdk_SOURCE_DIR}/c++/include
    ${dynamixel_sdk_SOURCE_DIR}/c++/include/dynamixel_sdk)
  target_compile_options(dynamixel_sdk PRIVATE -w)
endif()

if(SIM2SERVO_BUILD_TESTS)
  FetchContent_Declare(Catch2
    URL https://github.com/catchorg/Catch2/archive/refs/tags/v3.7.1.tar.gz
    URL_HASH SHA256=c991b247a1a0d7bb9c39aa35faf0fe9e19764213f28ffba3109388e62ee0269c
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  FetchContent_MakeAvailable(Catch2)
endif()

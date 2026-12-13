cmake_minimum_required(VERSION 3.16)
project(mc_framework_q1_c LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

# ── 检测平台 ──
if(CMAKE_TOOLCHAIN_FILE)
    set(IS_CROSS_COMPILE ON)
    message(STATUS "=== Cross-compiling for aarch64 ===")
else()
    set(IS_CROSS_COMPILE OFF)
    message(STATUS "=== Native build (x86_64) ===")
endif()

# ── ROS2 ──
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# ── aimdk_msgs ──
find_package(aimdk_msgs REQUIRED)

# ── ONNX Runtime ──
if(IS_CROSS_COMPILE)
    set(ONNXRUNTIME_DIR /opt/aarch64-sysroot/usr/local/onnxruntime)
else()
    if(DEFINED ENV{ONNXRUNTIME_DIR})
        set(ONNXRUNTIME_DIR $ENV{ONNXRUNTIME_DIR})
    else()
        set(ONNXRUNTIME_DIR "/usr/local/onnxruntime")
    endif()
    if(NOT EXISTS ${ONNXRUNTIME_DIR}/include/onnxruntime_cxx_api.h)
        message(FATAL_ERROR "onnxruntime header not found: ${ONNXRUNTIME_DIR}/include/onnxruntime_cxx_api.h")
    endif()
    if(NOT EXISTS ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so)
        message(FATAL_ERROR "onnxruntime library not found: ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so")
    endif()
    set(ONNXRUNTIME_INCLUDE_DIR ${ONNXRUNTIME_DIR}/include)
    set(ONNXRUNTIME_LIBRARY ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so)
endif()
if(ONNXRUNTIME_DIR AND NOT ONNXRUNTIME_LIBRARY)
    set(ONNXRUNTIME_INCLUDE_DIR ${ONNXRUNTIME_DIR}/include)
    set(ONNXRUNTIME_LIBRARY ${ONNXRUNTIME_DIR}/lib/libonnxruntime.so)
endif()
if(NOT EXISTS ${ONNXRUNTIME_LIBRARY})
    message(FATAL_ERROR "onnxruntime .so not found: ${ONNXRUNTIME_LIBRARY}")
endif()

# ── ryml ──
set(RYML_DEFAULT_CALLBACK_USES_EXCEPTIONS ON CACHE BOOL "" FORCE)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ── spdlog + ryml (prefer local install, fallback to FetchContent) ──
include(FetchContent)

# spdlog: apt install libspdlog-dev
find_package(spdlog QUIET)
if(spdlog_FOUND)
    message(STATUS "spdlog found locally: ${spdlog_VERSION}")
else()
    message(STATUS "spdlog not found locally, using FetchContent")
    FetchContent_Declare(
        spdlog
        GIT_REPOSITORY https://github.com/gabime/spdlog.git
        GIT_TAG v1.15.0
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(spdlog)
endif()

# ryml: apt install libryml-dev  OR  manual clone to build/_deps/ryml-src
find_package(ryml QUIET)
if(ryml_FOUND)
    message(STATUS "ryml found locally: ${ryml_VERSION}")
else()
    # Check if user manually cloned ryml to build/_deps/ryml-src
    if(EXISTS "${CMAKE_BINARY_DIR}/_deps/ryml-src/CMakeLists.txt")
        message(STATUS "ryml found in _deps/ryml-src (manual clone)")
        add_subdirectory("${CMAKE_BINARY_DIR}/_deps/ryml-src" "${CMAKE_BINARY_DIR}/_deps/ryml-build")
    else()
        message(STATUS "ryml not found locally, using FetchContent")
        FetchContent_Declare(
            ryml
            GIT_REPOSITORY https://github.com/biojppm/rapidyaml.git
            GIT_TAG v0.12.0
        )
        FetchContent_MakeAvailable(ryml)
    endif()
endif()

# ── Core 静态库 ──
# 四层 Clean Architecture:
#   entities  — 核心类型 (shared_types, quaternion, config)
#   use_cases — 业务逻辑 (slot, scheduler, sequencer, factory...)
#   adapters  — 外部接口 (runner 实现, ONNX 推理, ROS2 HAL, shared_memory)
#   common    — 跨层工具 (config_parser, cnpy, threads, pipeline, index_map)
add_library(c_mc_core STATIC
    # entities
    src/entities/shared_types.h
    src/entities/quaternion.h
    src/entities/config.h
    # use_cases
    src/use_cases/slot.cpp
    src/use_cases/preload_pool.cpp
    src/use_cases/transition_validator.cpp
    src/use_cases/action_sequencer.cpp
    src/use_cases/action_scheduler.cpp
    src/use_cases/runner_factory.cpp
    # adapters
    src/adapters/inference.cpp
    src/adapters/unified_policy.cpp
    src/adapters/gravity_guard.cpp
    src/adapters/mc_core_bridge_runner.cpp
    src/adapters/ros2_hal.cpp
    src/adapters/shared_memory.cpp
    # common
    src/common/cnpy.cpp
    src/common/action_config_parser.cpp
    src/common/threads.cpp
    src/common/pipeline.h
    src/common/index_map.h
)
target_include_directories(c_mc_core PUBLIC
    include         # 公共接口头文件 (must come before src/ to resolve entities/runner_base.h correctly)
    PRIVATE
    src             # main.cpp / main_phase7.cpp 入口
    src/entities    # shared_types.h, quaternion.h, config.h, joint_command_buffer.h
    src/adapters    # runner 实现, policy 实现
    src/common      # config_parser.h, cnpy.h, robot_config.h
    ${ONNXRUNTIME_INCLUDE_DIR}
)

target_link_libraries(c_mc_core ${ONNXRUNTIME_LIBRARY} pthread ryml z)
ament_target_dependencies(c_mc_core rclcpp sensor_msgs aimdk_msgs)

set_target_properties(c_mc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ── Executable ──
add_executable(stand_up_mimic src/main.cpp)

# stand_up_mimic 需要访问库的内部头文件 (runner 实现、Q1 注册模板等)
target_include_directories(stand_up_mimic PRIVATE
    include         # must come before src/ to resolve entities/runner_base.h correctly
    src             # main.cpp 入口
    src/entities    # shared_types.h, quaternion.h, config.h
    src/adapters    # runner 实现, policy 实现
    src/common      # config_parser.h, cnpy.h, robot_config.h
    ${ONNXRUNTIME_INCLUDE_DIR}
)

ament_target_dependencies(stand_up_mimic rclcpp sensor_msgs aimdk_msgs)

if(UNIX AND NOT APPLE)
    target_link_libraries(stand_up_mimic
        -Wl,--whole-archive c_mc_core -Wl,--no-whole-archive
        spdlog::spdlog ryml::ryml)
else()
    target_link_libraries(stand_up_mimic c_mc_core spdlog::spdlog ryml::ryml)
endif()

if(IS_CROSS_COMPILE)
    target_link_options(stand_up_mimic PRIVATE -Wl,-rpath,/opt/ros/humble/lib -Wl,-rpath,\$ORIGIN/lib -Wl,-rpath,\$ORIGIN/../lib)
endif()

# 编译完成后自动拷贝 libonnxruntime 所有 .so 文件到 build 目录（含版本号软链接）
add_custom_command(TARGET stand_up_mimic POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:stand_up_mimic>
    COMMAND bash -c "cp -a ${ONNXRUNTIME_LIBRARY}* $<TARGET_FILE_DIR:stand_up_mimic>/"
)

install(TARGETS stand_up_mimic DESTINATION lib/${PROJECT_NAME})

ament_package()

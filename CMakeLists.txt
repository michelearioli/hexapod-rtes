cmake_minimum_required(VERSION 3.18)
project(hexapod_rtes LANGUAGES C)

# --- Language standard --------------------------------------------------------
# Strict C11 (no GNU extensions), but we explicitly ask glibc for the POSIX/GNU
# functions we need: clock_nanosleep, pthread affinity (CPU_SET), etc.
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# Default build type: optimized but with debug symbols (usable with gdb).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# --- Dependencies -------------------------------------------------------------
# MuJoCo: prebuilt release tarball, no CMake package shipped -> locate by path.
# Override with: cmake -DMUJOCO_DIR=/other/path ..
set(MUJOCO_DIR "$ENV{HOME}/.local/opt/mujoco" CACHE PATH "MuJoCo install directory")
find_library(MUJOCO_LIB mujoco PATHS "${MUJOCO_DIR}/lib" NO_DEFAULT_PATH REQUIRED)

find_package(glfw3 3.3 REQUIRED)   # window, OpenGL context, keyboard/mouse
find_package(Threads REQUIRED)     # pthread

# Settings shared by every target (program, library, tests).
add_compile_definitions(_GNU_SOURCE)      # POSIX/GNU functions, M_PI
add_compile_options(-Wall -Wextra -Wpedantic)

# --- Locomotion library: kinematics + gait. Pure math, no MuJoCo, no threads --
add_library(locomotion STATIC src/kinematics.c src/gait.c)
target_include_directories(locomotion PUBLIC src)
target_link_libraries(locomotion PUBLIC m)

# --- Executable ---------------------------------------------------------------
add_executable(hexapod
  src/main.c
  src/shared_state.c
  src/rt_utils.c
  src/physics_thread.c
  src/gait_thread.c
  src/state_estimator.c
  src/supervisor.c
  src/monitor.c
  src/cpu_load_thread.c)

target_include_directories(hexapod PRIVATE "${MUJOCO_DIR}/include")
target_link_libraries(hexapod PRIVATE locomotion "${MUJOCO_LIB}" glfw Threads::Threads m)

target_compile_definitions(hexapod PRIVATE MODEL_DIR="${CMAKE_SOURCE_DIR}/models"
                                           LOG_DIR="${CMAKE_SOURCE_DIR}/logs")

# libmujoco.so is not in a system path: embed its directory in the binary
# (RPATH) so it runs without setting LD_LIBRARY_PATH.
set_target_properties(hexapod PROPERTIES BUILD_RPATH "${MUJOCO_DIR}/lib")

# --- Tests (run with: ctest --test-dir build) ---------------------------------
enable_testing()
add_executable(test_kinematics tests/test_kinematics.c)
target_link_libraries(test_kinematics PRIVATE locomotion)
add_test(NAME kinematics COMMAND test_kinematics)

add_executable(test_gait tests/test_gait.c)
target_link_libraries(test_gait PRIVATE locomotion)
add_test(NAME gait COMMAND test_gait)

# Model vs common.h: needs MuJoCo to load hexapod.xml.
add_executable(test_model tests/test_model.c)
target_include_directories(test_model PRIVATE "${MUJOCO_DIR}/include")
target_link_libraries(test_model PRIVATE locomotion "${MUJOCO_LIB}" m)
target_compile_definitions(test_model PRIVATE MODEL_DIR="${CMAKE_SOURCE_DIR}/models")
set_target_properties(test_model PROPERTIES BUILD_RPATH "${MUJOCO_DIR}/lib")
add_test(NAME model COMMAND test_model)

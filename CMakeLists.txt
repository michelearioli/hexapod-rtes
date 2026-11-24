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
find_package(Threads REQUIRED)     # pthread (used from phase 4)

# --- Executable ---------------------------------------------------------------
add_executable(hexapod src/main.c)

target_include_directories(hexapod PRIVATE "${MUJOCO_DIR}/include")
target_link_libraries(hexapod PRIVATE "${MUJOCO_LIB}" glfw Threads::Threads m)

target_compile_definitions(hexapod PRIVATE
  _GNU_SOURCE
  MODEL_DIR="${CMAKE_SOURCE_DIR}/models")

target_compile_options(hexapod PRIVATE -Wall -Wextra -Wpedantic)

# libmujoco.so is not in a system path: embed its directory in the binary
# (RPATH) so it runs without setting LD_LIBRARY_PATH.
set_target_properties(hexapod PROPERTIES BUILD_RPATH "${MUJOCO_DIR}/lib")

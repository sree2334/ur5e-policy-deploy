cmake_minimum_required(VERSION 3.16)
project(ur5e_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# MuJoCo: point MUJOCO_DIR at a release folder or at the pip package
# (python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))").
set(MUJOCO_DIR "" CACHE PATH "Folder that contains include/mujoco and libmujoco.so*")
find_path(MUJOCO_INCLUDE mujoco/mujoco.h HINTS ${MUJOCO_DIR}/include REQUIRED)
file(GLOB MUJOCO_LIB_CANDIDATES ${MUJOCO_DIR}/libmujoco.so* ${MUJOCO_DIR}/lib/libmujoco.so*)
list(FILTER MUJOCO_LIB_CANDIDATES EXCLUDE REGEX "filament")
list(GET MUJOCO_LIB_CANDIDATES 0 MUJOCO_LIB)
message(STATUS "MuJoCo: ${MUJOCO_LIB}")

set(CHUNK_CORE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(../chunk_core chunk_core)

add_executable(ur5e_bench ur5e_bench.cpp)
target_include_directories(ur5e_bench PRIVATE ${MUJOCO_INCLUDE})
target_link_libraries(ur5e_bench chunk_core ${MUJOCO_LIB})
target_compile_options(ur5e_bench PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(ur5e_bench PROPERTIES BUILD_RPATH "${MUJOCO_DIR}")

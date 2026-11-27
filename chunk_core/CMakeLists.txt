cmake_minimum_required(VERSION 3.16)
project(chunk_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(CHUNK_CORE_BUILD_TESTS "Build unit tests" ON)
set(CHUNK_CORE_SANITIZER "" CACHE STRING "Empty, 'address' (ASan+UBSan) or 'thread' (TSan)")

if(CHUNK_CORE_SANITIZER STREQUAL "address")
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
elseif(CHUNK_CORE_SANITIZER STREQUAL "thread")
  add_compile_options(-fsanitize=thread)
  add_link_options(-fsanitize=thread)
endif()

add_library(chunk_core src/interpolation.cpp src/executor.cpp)
target_include_directories(chunk_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(chunk_core PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Werror)
set_target_properties(chunk_core PROPERTIES POSITION_INDEPENDENT_CODE ON)  # linked into a plugin

install(TARGETS chunk_core EXPORT chunk_coreTargets ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

add_executable(bench_update bench/bench_update.cpp)
target_link_libraries(bench_update chunk_core)

if(CHUNK_CORE_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  include(GoogleTest)
  foreach(t triple_buffer interpolation executor)
    add_executable(test_${t} test/test_${t}.cpp)
    target_link_libraries(test_${t} chunk_core GTest::gtest_main Threads::Threads)
    gtest_discover_tests(test_${t})
  endforeach()
  # The allocation counter replaces operator new, which the sanitizers also do.
  if(CHUNK_CORE_SANITIZER STREQUAL "")
    add_executable(test_realtime test/test_realtime.cpp)
    target_link_libraries(test_realtime chunk_core GTest::gtest_main)
    gtest_discover_tests(test_realtime)
  endif()
endif()

add_executable(strategy_demo examples/strategy_demo.cpp)
target_link_libraries(strategy_demo chunk_core)

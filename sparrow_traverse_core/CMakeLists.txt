cmake_minimum_required(VERSION 3.16)
project(sparrow_traverse_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Header-only library. No ROS, no GDAL.
add_library(sparrow_traverse_core INTERFACE)
add_library(sparrow_traverse::core ALIAS sparrow_traverse_core)
target_include_directories(sparrow_traverse_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(sparrow_traverse_core INTERFACE cxx_std_17)
set_target_properties(sparrow_traverse_core PROPERTIES EXPORT_NAME core)

option(SPARROW_BUILD_TESTS "Build unit tests" ON)
option(SPARROW_BUILD_BENCH "Build benchmark" ON)
option(SPARROW_SANITIZE "ASan+UBSan" OFF)

set(SPARROW_WARN -Wall -Wextra -Wpedantic -Wshadow -Wno-sign-conversion)
if(SPARROW_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

if(SPARROW_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  enable_testing()
  add_executable(sparrow_core_tests tests/test_mock.cpp tests/test_dem.cpp tests/test_smoothing.cpp tests/test_planner.cpp tests/test_goal.cpp tests/test_route.cpp)
  target_link_libraries(sparrow_core_tests PRIVATE sparrow_traverse_core GTest::gtest_main)
  target_compile_options(sparrow_core_tests PRIVATE ${SPARROW_WARN})
  include(GoogleTest)
  gtest_discover_tests(sparrow_core_tests)
endif()

if(SPARROW_BUILD_BENCH AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/bench/benchmark.cpp)
  add_executable(sparrow_bench bench/benchmark.cpp)
  target_link_libraries(sparrow_bench PRIVATE sparrow_traverse_core)
  target_compile_options(sparrow_bench PRIVATE ${SPARROW_WARN})
endif()

add_executable(sparrow_curvature_report examples/curvature_report.cpp)
target_link_libraries(sparrow_curvature_report PRIVATE sparrow_traverse_core)
target_compile_options(sparrow_curvature_report PRIVATE ${SPARROW_WARN})

add_executable(sparrow_plan examples/sparrow_plan.cpp)
target_link_libraries(sparrow_plan PRIVATE sparrow_traverse_core)
target_compile_options(sparrow_plan PRIVATE ${SPARROW_WARN})

# ---- install + export so the ROS package can find_package(sparrow_traverse_core) ----
include(GNUInstallDirs)
install(DIRECTORY include/ DESTINATION include)
install(TARGETS sparrow_traverse_core EXPORT sparrow_traverse_coreTargets)
install(EXPORT sparrow_traverse_coreTargets NAMESPACE sparrow_traverse:: DESTINATION share/sparrow_traverse_core/cmake)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/sparrow_traverse_coreConfig.cmake
"include(\"\${CMAKE_CURRENT_LIST_DIR}/sparrow_traverse_coreTargets.cmake\")\n")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/sparrow_traverse_coreConfig.cmake DESTINATION share/sparrow_traverse_core/cmake)

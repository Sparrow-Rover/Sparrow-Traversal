cmake_minimum_required(VERSION 3.21)
project(sparrow_ground_control LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Gui Qml Quick QuickControls2 QuickDialogs2 QuickShapes Concurrent Test)

# The planner is the same header-only C++ the rover runs; link it directly (no server, no JSON hop to plan).
set(SPARROW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SPARROW_BUILD_BENCH OFF CACHE BOOL "" FORCE)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../sparrow_traverse_core ${CMAKE_CURRENT_BINARY_DIR}/core EXCLUDE_FROM_ALL)

qt_add_library(gc_lib STATIC src/terrain_source.cpp src/backend.cpp src/report_pdf.cpp)
target_include_directories(gc_lib PUBLIC src)
target_link_libraries(gc_lib PUBLIC Qt6::Core Qt6::Gui Qt6::Concurrent sparrow_traverse_core)
target_compile_options(gc_lib PRIVATE -Wall -Wextra -Wno-sign-conversion)

qt_add_executable(sparrow_ground_control src/main.cpp)
set_source_files_properties(qml/Theme.qml PROPERTIES QT_QML_SINGLETON_TYPE TRUE)
qt_add_qml_module(sparrow_ground_control
  URI SparrowGC VERSION 1.0
  QML_FILES qml/Main.qml qml/Theme.qml qml/Icon.qml qml/Card.qml qml/Seg.qml qml/Toggle.qml qml/NumberField.qml
            qml/IconBtn.qml qml/Btn.qml qml/StatTile.qml qml/Badge.qml
  SOURCES src/map_view.cpp src/map_view.h src/chart_item.cpp src/chart_item.h)
target_link_libraries(sparrow_ground_control PRIVATE gc_lib Qt6::Quick Qt6::QuickControls2 Qt6::QuickDialogs2 Qt6::QuickShapes Qt6::Qml)
target_compile_options(sparrow_ground_control PRIVATE -Wall -Wextra -Wno-sign-conversion)

enable_testing()
qt_add_executable(gc_tests tests/tst_ground_control.cpp src/map_view.cpp src/chart_item.cpp)
target_link_libraries(gc_tests PRIVATE gc_lib Qt6::Test Qt6::Quick Qt6::Qml)
add_test(NAME gc_tests COMMAND gc_tests)

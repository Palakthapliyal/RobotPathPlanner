cmake_minimum_required(VERSION 3.16)
project(RobotPathPlanner VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(RPP_BUILD_GUI   "Build the SFML 3 visualiser"      ON)
option(RPP_BUILD_TESTS "Build the unit tests (CTest)"     ON)

# ---- core library: grid + algorithms, no SFML dependency -------------------
add_library(rpp_core STATIC
  src/core/grid.cpp
  src/core/pathfinder.cpp
  src/core/bfs.cpp
  src/core/best_first.cpp
  src/core/map_io.cpp
)
target_include_directories(rpp_core PUBLIC include)

if(MSVC)
  target_compile_options(rpp_core PRIVATE /W4)
else()
  target_compile_options(rpp_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

# ---- GUI --------------------------------------------------------------------
if(RPP_BUILD_GUI)
  find_package(SFML 3 COMPONENTS Graphics REQUIRED)

  add_executable(robot_gui src/main.cpp src/app.cpp)
  target_link_libraries(robot_gui PRIVATE rpp_core SFML::Graphics)

  if(MSVC)
    target_compile_options(robot_gui PRIVATE /W4)
  else()
    target_compile_options(robot_gui PRIVATE -Wall -Wextra)
  endif()

  # Make ./assets (optional custom font) available next to the executable.
  add_custom_command(TARGET robot_gui POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            ${CMAKE_SOURCE_DIR}/assets $<TARGET_FILE_DIR:robot_gui>/assets)
endif()

# ---- tests ------------------------------------------------------------------
if(RPP_BUILD_TESTS)
  enable_testing()
  add_executable(rpp_tests tests/test_main.cpp)
  target_link_libraries(rpp_tests PRIVATE rpp_core)
  add_test(NAME rpp_tests COMMAND rpp_tests)
endif()

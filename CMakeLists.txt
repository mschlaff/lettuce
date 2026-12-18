cmake_minimum_required(VERSION 3.16)
project(lettuce LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(LETTUCE_SANITIZE "Build with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)

add_library(lettuce_core
  src/pid.cpp
  src/aircraft.cpp
  src/autopilot.cpp
  src/navigator.cpp
  src/sim.cpp
  src/replay.cpp
  src/json.cpp
  src/mission.cpp
  src/sensors.cpp
  src/camera.cpp
  src/ekf.cpp
  src/montecarlo.cpp
  src/search.cpp
  src/team.cpp
)
target_include_directories(lettuce_core PUBLIC include)
find_package(Threads REQUIRED)
target_link_libraries(lettuce_core PUBLIC Threads::Threads)
target_compile_options(lettuce_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)

if(LETTUCE_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
  target_compile_options(lettuce_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(lettuce_core PUBLIC -fsanitize=address,undefined)
endif()

add_executable(lettuce src/main.cpp)
target_link_libraries(lettuce PRIVATE lettuce_core)
target_compile_options(lettuce PRIVATE -Wall -Wextra)

add_executable(lettuce_mc src/mc_main.cpp)
target_link_libraries(lettuce_mc PRIVATE lettuce_core)
target_compile_options(lettuce_mc PRIVATE -Wall -Wextra)

enable_testing()
add_executable(lettuce_tests tests/test_main.cpp)
target_link_libraries(lettuce_tests PRIVATE lettuce_core)
target_compile_options(lettuce_tests PRIVATE -Wall -Wextra)
add_test(NAME lettuce_tests COMMAND lettuce_tests)

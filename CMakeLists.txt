cmake_minimum_required(VERSION 3.16)
project(uav_sil_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(UAVSIM_SANITIZE "Build with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)

add_library(uavsim
  src/pid.cpp
  src/aircraft.cpp
  src/autopilot.cpp
  src/navigator.cpp
  src/sim.cpp
  src/replay.cpp
  src/json.cpp
  src/mission.cpp
)
target_include_directories(uavsim PUBLIC include)
target_compile_options(uavsim PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)

if(UAVSIM_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
  target_compile_options(uavsim PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(uavsim PUBLIC -fsanitize=address,undefined)
endif()

add_executable(uav_sim src/main.cpp)
target_link_libraries(uav_sim PRIVATE uavsim)
target_compile_options(uav_sim PRIVATE -Wall -Wextra)

enable_testing()
add_executable(uavsim_tests tests/test_main.cpp)
target_link_libraries(uavsim_tests PRIVATE uavsim)
target_compile_options(uavsim_tests PRIVATE -Wall -Wextra)
add_test(NAME uavsim_tests COMMAND uavsim_tests)

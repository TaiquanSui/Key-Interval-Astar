cmake_minimum_required(VERSION 3.14)
project(KeyIntervalAStar LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# KIA* itself: no dependency beyond the C++17 standard library
add_library(kia STATIC src/KeyIntervalGraph.cpp src/KIAStar.cpp)
target_include_directories(kia PUBLIC src)

add_executable(kia_benchmark tools/kia_benchmark.cpp tools/MovingAI.cpp)
target_link_libraries(kia_benchmark PRIVATE kia)

enable_testing()
add_executable(kia_test test/kia_test.cpp)
target_include_directories(kia_test PRIVATE tools)
target_link_libraries(kia_test PRIVATE kia)
add_test(NAME kia_test COMMAND kia_test)
add_test(NAME example COMMAND kia_benchmark --verify
         ${CMAKE_CURRENT_SOURCE_DIR}/examples/figure1.map ${CMAKE_CURRENT_SOURCE_DIR}/examples/figure1.map.scen)

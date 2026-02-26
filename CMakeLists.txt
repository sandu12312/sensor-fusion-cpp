cmake_minimum_required(VERSION 3.14)
project(sensor_fusion VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(include)

# shared library with the core logic
set(FUSION_SOURCES
    src/KalmanTracker.cpp
    src/DataAssociation.cpp
    src/SensorReader.cpp
    src/FusionEngine.cpp
)

add_library(fusion_lib ${FUSION_SOURCES})

find_package(Threads REQUIRED)
target_link_libraries(fusion_lib Threads::Threads)

# main executable
add_executable(sensor_fusion src/main.cpp)
target_link_libraries(sensor_fusion fusion_lib)

# test executable
add_executable(test_fusion tests/test_fusion.cpp)
target_link_libraries(test_fusion fusion_lib)

enable_testing()
add_test(NAME fusion_test COMMAND test_fusion)

# create output directory next to the binary
file(MAKE_DIRECTORY "${CMAKE_SOURCE_DIR}/output")

if(MSVC)
    target_compile_options(fusion_lib PRIVATE /W4)
    target_compile_options(sensor_fusion PRIVATE /W4)
    target_compile_options(test_fusion PRIVATE /W4)
else()
    target_compile_options(fusion_lib PRIVATE -Wall -Wextra -Wpedantic)
    target_compile_options(sensor_fusion PRIVATE -Wall -Wextra)
    target_compile_options(test_fusion PRIVATE -Wall -Wextra)
endif()

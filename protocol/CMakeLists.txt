cmake_minimum_required(VERSION 3.20)
project(telemetry_protocol CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The protocol as a small library. The same sources will later build on the ESP32.
add_library(telemetry src/protocol.cpp src/imu_sample.cpp)
target_include_directories(telemetry PUBLIC include)

# C++ unit tests, run with ctest.
add_executable(test_protocol tests/test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE telemetry)

# Prints N encoded IMU frames as hex; Python checks its own encoder against it.
add_executable(make_stream tools/make_stream.cpp)
target_link_libraries(make_stream PRIVATE telemetry)

# On Windows with MinGW, bundle the C++ runtime so the .exe runs anywhere.
if(MINGW)
    target_link_options(test_protocol PRIVATE -static)
    target_link_options(make_stream PRIVATE -static)
endif()

enable_testing()
add_test(NAME test_protocol COMMAND test_protocol)

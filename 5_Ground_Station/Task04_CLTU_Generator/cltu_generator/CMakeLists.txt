cmake_minimum_required(VERSION 3.20)
project(cltu_generator)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(cltu_core STATIC
        bytes.cpp
        crc16.cpp
        pus.cpp
        tc_frame.cpp
        randomizer.cpp
        bch.cpp
        cltu.cpp
        chain.cpp
        file_io.cpp
        settings.cpp
        inspect.cpp
        verify.cpp
        report.cpp)
target_include_directories(cltu_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

add_executable(cltu_cli main.cpp)
target_link_libraries(cltu_cli cltu_core)

add_executable(cltu_tests tests.cpp)
target_link_libraries(cltu_tests cltu_core)

file(COPY sample_vectors.txt sample_config.cfg DESTINATION ${CMAKE_BINARY_DIR})

cmake_minimum_required(VERSION 3.16)

project(test_calibration)

set(CMAKE_CXX_STANDARD 17)

find_package(Eigen3 REQUIRED)

include_directories(
    include
)

add_executable(
    test_calibration
    main.cpp
    src/data_generator.cpp
    src/optimizer.cpp
)

target_link_libraries(
    test_calibration
    Eigen3::Eigen
)
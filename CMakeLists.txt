# mipe: the pose of a capsule with a magnet and an IMU, from an array of magnetometers.

cmake_minimum_required(VERSION 3.25)
project(mipe VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Linked PRIVATE into mipe's own targets, so that nobody else's code is judged by it.
add_library(mipe_warnings INTERFACE)
target_compile_options(mipe_warnings INTERFACE
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wpedantic -Wconversion)

find_package(Eigen3 CONFIG REQUIRED)
find_package(Ceres CONFIG REQUIRED)

enable_testing()
include(GoogleTest)
find_package(GTest CONFIG REQUIRED)

add_subdirectory(mipe)
add_subdirectory(mipe-io)
add_subdirectory(apps)

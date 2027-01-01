# The files of mipe. Nothing else knows HDF5 or YAML.

find_package(hdf5 CONFIG REQUIRED)
find_package(glaze CONFIG REQUIRED)

add_library(mipe_io STATIC
    path.cpp
    recording.cpp
    system.cpp)
target_link_libraries(mipe_io PUBLIC mipe PRIVATE hdf5::hdf5_cpp-static glaze::glaze mipe_warnings)

add_executable(mipe_io_test
    path.test.cpp
    recording.test.cpp
    round_trip.test.cpp
    system.test.cpp)
target_compile_definitions(mipe_io_test PRIVATE
    MIPE_TESTDATA="${PROJECT_SOURCE_DIR}/testdata"
    MIPE_KNOWN="${PROJECT_SOURCE_DIR}/runs/known.yaml")
target_link_libraries(mipe_io_test PRIVATE
    mipe_io mipe_testing mipe_warnings hdf5::hdf5_cpp-static GTest::gmock_main)
gtest_discover_tests(mipe_io_test)

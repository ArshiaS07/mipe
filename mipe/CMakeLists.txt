# The library, a folder for each topic. A part is <part>.hpp, <part>.cpp where it needs one, and <part>.test.cpp.
add_library(mipe INTERFACE)
target_include_directories(mipe INTERFACE ${PROJECT_SOURCE_DIR})

add_executable(mipe_test
    time/time.test.cpp)
target_link_libraries(mipe_test PRIVATE mipe mipe_warnings GTest::gmock_main)
gtest_discover_tests(mipe_test)

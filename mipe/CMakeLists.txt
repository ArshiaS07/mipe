# The library, a folder for each topic. A part is <part>.hpp, <part>.cpp where it needs one, and <part>.test.cpp.
add_library(mipe INTERFACE)
target_include_directories(mipe INTERFACE ${PROJECT_SOURCE_DIR})
target_link_libraries(mipe INTERFACE Eigen3::Eigen)

add_executable(mipe_test
    geometry/derivative.test.cpp
    geometry/gaussian.test.cpp
    geometry/manifold.test.cpp
    geometry/se3.test.cpp
    geometry/so3.test.cpp
    models/imu.test.cpp
    models/magnet.test.cpp
    models/magnetometer.test.cpp
    models/transducer.test.cpp
    samples/interpolate.test.cpp
    time/time.test.cpp)
target_link_libraries(mipe_test PRIVATE mipe mipe_warnings Ceres::ceres GTest::gmock_main)
gtest_discover_tests(mipe_test)

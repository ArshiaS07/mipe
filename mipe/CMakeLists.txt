# The library, a folder for each topic. A part is <part>.hpp, <part>.cpp where it needs one, and <part>.test.cpp.
add_library(mipe STATIC
    calibration/calibrate.cpp
    calibration/imu.cpp
    calibration/magnetometer.cpp
    calibration/noise.cpp
    calibration/solve.cpp
    simulation/simulate.cpp)
target_include_directories(mipe PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(mipe PUBLIC Eigen3::Eigen PRIVATE Ceres::ceres mipe_warnings)

# What the tests of several folders share, those of mipe-io too.
add_library(mipe_testing STATIC testing/made_up_rig.cpp)
target_link_libraries(mipe_testing PUBLIC mipe PRIVATE mipe_warnings)

add_executable(mipe_test
    calibration/calibrate.test.cpp
    calibration/imu.test.cpp
    calibration/magnetometer.test.cpp
    calibration/noise.test.cpp
    calibration/solve.test.cpp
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
    simulation/curve.test.cpp
    simulation/simulate.test.cpp
    time/time.test.cpp)
target_link_libraries(mipe_test PRIVATE mipe_testing mipe_warnings Ceres::ceres GTest::gmock_main)
gtest_discover_tests(mipe_test)

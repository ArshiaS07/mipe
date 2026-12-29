# The programs in C++, one source for each.

find_package(CLI11 CONFIG REQUIRED)

add_executable(mipe-calibrate calibrate.cpp)
target_compile_definitions(mipe-calibrate PRIVATE MIPE_VERSION="${PROJECT_VERSION}")
target_link_libraries(mipe-calibrate PRIVATE mipe_io CLI11::CLI11 mipe_warnings)

function(mipe_calibrate_test name expected)
    add_test(NAME MipeCalibrate.${name} COMMAND mipe-calibrate ${ARGN})
    set_tests_properties(MipeCalibrate.${name} PROPERTIES PASS_REGULAR_EXPRESSION "${expected}")
endfunction()
set(example ${PROJECT_SOURCE_DIR}/testdata/recording.h5
    --known ${PROJECT_SOURCE_DIR}/runs/known.yaml --output nowhere/system.yaml)
mipe_calibrate_test(SaysWhatARecordingLacks "4 readings.*3 of the IMU, in swing.*no section .rest"
    ${example} --magnet 0.04 0 0.3)
mipe_calibrate_test(TakesTheMagnetInMetres "--magnet.*not in range" ${example} --magnet 40 0 300)
mipe_calibrate_test(NeedsARecording "RECORDING is required")
add_test(NAME MipeCalibrate.FailsWithoutASection
    COMMAND mipe-calibrate ${example} --magnet 0.04 0 0.3)
set_tests_properties(MipeCalibrate.FailsWithoutASection PROPERTIES WILL_FAIL TRUE)

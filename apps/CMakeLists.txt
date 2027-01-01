# The programs in C++, one source for each.

find_package(CLI11 CONFIG REQUIRED)

function(mipe_program name source)
    add_executable(${name} ${source})
    target_compile_definitions(${name} PRIVATE MIPE_VERSION="${PROJECT_VERSION}")
    target_link_libraries(${name} PRIVATE mipe_io CLI11::CLI11 mipe_warnings)
endfunction()
mipe_program(mipe-calibrate calibrate.cpp)
mipe_program(mipe-simulate simulate.cpp)

# A test that looks for a text in what a program says, whether it succeeds or not.
function(mipe_says test expected)
    add_test(NAME ${test} COMMAND ${ARGN})
    set_tests_properties(${test} PROPERTIES PASS_REGULAR_EXPRESSION "${expected}")
endfunction()

set(testdata ${PROJECT_SOURCE_DIR}/testdata)

set(calibrate mipe-calibrate ${testdata}/recording.h5 --known ${PROJECT_SOURCE_DIR}/runs/known.yaml
    --output nowhere/system.yaml)
mipe_says(MipeCalibrate.SaysWhatARecordingLacks
    "4 readings.*3 of the IMU, in swing.*no section .rest" ${calibrate} --magnet 0.04 0 0.3)
mipe_says(MipeCalibrate.TakesTheMagnetInMetres "--magnet.*not in range"
    ${calibrate} --magnet 40 0 300)
mipe_says(MipeCalibrate.NeedsARecording "RECORDING is required" mipe-calibrate)
add_test(NAME MipeCalibrate.FailsWithoutASection COMMAND ${calibrate} --magnet 0.04 0 0.3)
set_tests_properties(MipeCalibrate.FailsWithoutASection PROPERTIES WILL_FAIL TRUE)

set(simulate mipe-simulate ${testdata}/path.txt --system ${testdata}/system.yaml)
add_test(NAME MipeSimulate.MakesARecording COMMAND ${simulate} --output simulated.h5)
mipe_says(MipeSimulate.SaysWhatItHasMade
    "13.0 s, in rest .*5200 motions, 0 .*readings of 5 sensors, 0 .*-> simulated_2.h5"
    ${simulate} --output simulated_2.h5 --seed 2)
mipe_says(MipeSimulate.SaysWhichLineIsNoWaypoint "lab.yaml, line [0-9]+: .*eight numbers"
    mipe-simulate ${testdata}/lab.yaml --system ${testdata}/system.yaml --output nowhere.h5)
mipe_says(MipeSimulate.NeedsASystem "--system is required" mipe-simulate ${testdata}/path.txt)

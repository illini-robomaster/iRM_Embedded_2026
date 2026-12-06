# Host (native) test for the gyro bias estimator. Separate project, like
# tests/dbus_input: the firmware build sets up the ARM cross toolchain.
#
#   cmake -S tests/gyro_bias -B /tmp/irm-native-aim-tests
#   cmake --build /tmp/irm-native-aim-tests
#   (cd /tmp/irm-native-aim-tests && ctest --output-on-failure)

cmake_minimum_required(VERSION 3.10...3.25)
project(irm_gyro_bias_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

add_executable(test_gyro_bias test_gyro_bias.cc)
target_include_directories(test_gyro_bias PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../shared/libraries)
target_compile_options(test_gyro_bias PRIVATE -Wall -Wextra -Werror)

add_test(NAME gyro_bias COMMAND test_gyro_bias)

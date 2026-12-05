# Host (native) test for the native auto-aim CAN frames. Separate project, like
# tests/dbus_input: the firmware build sets up the ARM cross toolchain.
#
#   cmake -S tests/native_aim -B /tmp/irm-native-aim-tests
#   cmake --build /tmp/irm-native-aim-tests
#   (cd /tmp/irm-native-aim-tests && ctest --output-on-failure)

cmake_minimum_required(VERSION 3.10...3.25)
project(irm_native_aim_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

enable_testing()

add_executable(test_native_aim test_native_aim.cc)
target_include_directories(test_native_aim PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../shared/libraries)
target_compile_options(test_native_aim PRIVATE -Wall -Wextra -Werror)

add_test(NAME native_aim COMMAND test_native_aim)

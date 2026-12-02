# Host (PC) unit tests for the pure modules in src/app (Sensors, Control, Protocol).
# Separate project: it does NOT use the ARM toolchain.
#
#   cmake -S tests/host -B build-host && cmake --build build-host
#   ctest --test-dir build-host --output-on-failure      (or run the exe)
#
# AddressSanitizer + UBSan are enabled when the compiler supports them
# (Linux/WSL gcc or clang; MinGW gcc does not, the tests then run without).
cmake_minimum_required(VERSION 3.20)
project(thermal_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(APP_DIR "${REPO_ROOT}/src/app")
# Only the pure modules: Io.c and Tasks.c need FreeRTOS and the drivers.
set(APP_SOURCES "${APP_DIR}/Sensors.c" "${APP_DIR}/Control.c" "${APP_DIR}/Protocol.c")

add_executable(test_app test_app.c ${APP_SOURCES})
target_include_directories(test_app PRIVATE "${APP_DIR}" "${REPO_ROOT}/Lib")

# Host build of the components: no FreeRTOS, larger pools for the tests.
target_compile_definitions(test_app PRIVATE
        THERMAL_HOST_TEST
        TEMP_FILTER_POOL_SIZE=16U
        THERMAL_MODEL_POOL_SIZE=16U
        COOLING_CTRL_POOL_SIZE=16U
        ALARM_SEQ_POOL_SIZE=16U
        LCD_WRITER_POOL_SIZE=16U
        LINE_ASM_POOL_SIZE=16U
        THERMAL_CONFIG_POOL_SIZE=16U
        SNAPSHOT_STORE_POOL_SIZE=16U)
target_compile_options(test_app PRIVATE
        -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Werror -g -O1)

option(THERMAL_SANITIZE "Build with AddressSanitizer + UBSan when supported" ON)
if(THERMAL_SANITIZE)
    include(CheckCSourceRuns)
    set(CMAKE_REQUIRED_FLAGS "-fsanitize=address,undefined")
    set(CMAKE_REQUIRED_LINK_OPTIONS "-fsanitize=address,undefined")
    check_c_source_runs("int main(void) { return 0; }" THERMAL_HAVE_SANITIZERS)
    unset(CMAKE_REQUIRED_FLAGS)
    unset(CMAKE_REQUIRED_LINK_OPTIONS)
    if(THERMAL_HAVE_SANITIZERS)
        target_compile_options(test_app PRIVATE
                -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
        target_link_options(test_app PRIVATE -fsanitize=address,undefined)
        message(STATUS "Host tests: AddressSanitizer + UBSan enabled")
    else()
        message(WARNING "Host tests: this compiler cannot run ASan/UBSan; building without")
    endif()
endif()

enable_testing()
add_test(NAME app COMMAND test_app)

cmake_minimum_required(VERSION 3.16)
project(ra6t2_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

function(add_host_test name)
    add_executable(${name} ${ARGN})
    target_compile_definitions(${name} PRIVATE HOST_TEST=1)
    if(MSVC)
        target_compile_options(${name} PRIVATE /W4 /WX /wd4996 /utf-8)
    else()
        target_compile_options(${name} PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME ${name} COMMAND ${name})
endfunction()

# 1. Production A/B Ping-Pong NVRAM + NMI Fault Snapshot CRC32 + Power-Loss Injection
add_host_test(test_nvram
    test_nvram.c
    "${REPO_ROOT}/RA6T2_project/src/wdt/bsp_nvram.c"
)
target_include_directories(test_nvram PRIVATE
    "${REPO_ROOT}/RA6T2_project/src/wdt"
)

# 2. Production RA2E1 BMS SOC Fusion + Exhaustive 128-State FET Safety Invariant Matrix
add_host_test(test_bms_soc_safety
    test_bms_soc_safety.c
    "${REPO_ROOT}/ra2e1/bms_soc.c"
)
target_include_directories(test_bms_soc_safety PRIVATE
    "${REPO_ROOT}/ra2e1"
)

# 3. Dual-MCU CRC-8 (0x07) Frame Parser Resync/Fault-Injection + 256-pt Q15 S-Curve Planner
add_host_test(test_bms_proto_and_scurve
    test_bms_proto_and_scurve.c
)

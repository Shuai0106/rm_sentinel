# =============================================================================
#  firmware/tests/  —— 主机端单元测试（PC 上跑，不依赖任何硬件）
#
#  这是一个【独立 CMake 工程】，故意和固件工程分开：
#  固件工程用 arm-none-eabi 交叉编译，测试工程用本机编译器，
#  两边互不干扰，也不需要在固件构建里塞条件分支。
#
#  用法：
#      cmake -S firmware/tests -B build_host -G Ninja
#      cmake --build build_host
#      ctest --test-dir build_host --output-on-failure
# =============================================================================
cmake_minimum_required(VERSION 3.20)

project(fw_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

add_compile_options(-Wall -Wextra -Werror)

# -----------------------------------------------------------------------------
#  被测源码（只收纯逻辑模块：不 include HAL、不碰寄存器）
# -----------------------------------------------------------------------------
set(FW_LIB_SOURCES
    ../modules/common/crc.c
    ../modules/protocol/referee/frame.c
    ../modules/protocol/referee/decode.c
    ../modules/protocol/referee/state.c
    ../modules/protocol/vision/vision_proto.c
    ../modules/filter/ramp.c
    ../modules/filter/lpf.c
    ../modules/control/pid.c
    ../modules/power/power_model.c
    ../modules/gimbal/dual_yaw.c
    ../modules/gimbal/ballistics.c
    ../modules/motor/motor.c
    ../modules/motor/motor_mgr.c
    ../modules/motor/motor_dji.c
    ../modules/motor/motor_dm.c
    ../modules/motor/motor_drrobot.c
    ../config/motor_config.c
    ../app/state_machine/sm_core.c
    ../app/state_machine/sm_sentry.c
)

add_library(fw_under_test STATIC ${FW_LIB_SOURCES})
target_include_directories(fw_under_test PUBLIC
    ../modules/common
    ../modules/protocol/referee
    ../modules/protocol/vision
    ../modules/filter
    ../modules/control
    ../modules/power
    ../modules/gimbal
    ../modules/motor
    ../config
    ../app/state_machine
)

# -----------------------------------------------------------------------------
#  测试目标
# -----------------------------------------------------------------------------
enable_testing()

function(fw_add_test name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE fw_under_test)
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    add_test(NAME ${name} COMMAND ${name})
endfunction()

fw_add_test(test_crc test_crc.c)
fw_add_test(test_frame test_frame.c)
fw_add_test(test_decode test_decode.c)
fw_add_test(test_sm test_sm.c)
fw_add_test(test_state test_state.c)
fw_add_test(test_control test_control.c)
fw_add_test(test_power test_power.c)
fw_add_test(test_gimbal test_gimbal.c)
fw_add_test(test_motor test_motor.c)
fw_add_test(test_dji test_dji.c)
fw_add_test(test_dm test_dm.c)
fw_add_test(test_drrobot test_drrobot.c)
fw_add_test(test_motor_config test_motor_config.c)
fw_add_test(test_vision test_vision.c)

# =============================================================================
#  firmware/  —— 自写代码（app / modules / drivers / bsp / config）
#  由顶层 CMakeLists.txt 通过 add_subdirectory(firmware) 引入
#  CubeMX 重新生成代码不会触碰本目录
# =============================================================================

set(FW_VERSION "v0.1.0")
set(FW_BOARD   "STM32F407IGHx")

# -----------------------------------------------------------------------------
#  构建信息：把版本 + git hash 编进固件（准则 §9：现场可反查源码）
#  禁止使用 __DATE__ / __TIME__，用 SOURCE_DATE_EPOCH 保证可复现
# -----------------------------------------------------------------------------
execute_process(
    COMMAND git rev-parse --short=7 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE FW_GIT_HASH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(NOT FW_GIT_HASH)
    set(FW_GIT_HASH "nogit")
endif()

execute_process(
    COMMAND git status --porcelain --untracked-files=no
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE FW_GIT_DIRTY
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
)
if(FW_GIT_DIRTY)
    set(FW_GIT_HASH "${FW_GIT_HASH}-dirty")
endif()

if(DEFINED ENV{SOURCE_DATE_EPOCH})
    set(FW_BUILD_EPOCH "$ENV{SOURCE_DATE_EPOCH}")
else()
    set(FW_BUILD_EPOCH "0")
endif()

# git hash 变了要重新生成 build_info.h，否则提交后固件里还是旧 hash
# 监听 .git/index 与 .git/HEAD：每次 add / commit / checkout 都会触发 reconfigure
foreach(_gitdep ".git/index" ".git/HEAD")
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../${_gitdep}")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
            "${CMAKE_CURRENT_SOURCE_DIR}/../${_gitdep}")
    endif()
endforeach()

configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/config/build_info.h.in
    ${CMAKE_CURRENT_BINARY_DIR}/generated/build_info.h
    @ONLY
)

# -----------------------------------------------------------------------------
#  头文件路径
#  显式列出每个模块目录：源文件里统一写 #include "xxx.h"，不写相对路径
# -----------------------------------------------------------------------------
set(FW_INCLUDE_DIRS
    ${CMAKE_CURRENT_BINARY_DIR}/generated

    ${CMAKE_CURRENT_SOURCE_DIR}/app
    ${CMAKE_CURRENT_SOURCE_DIR}/app/diagnostics
    ${CMAKE_CURRENT_SOURCE_DIR}/app/modes
    ${CMAKE_CURRENT_SOURCE_DIR}/app/scheduler
    ${CMAKE_CURRENT_SOURCE_DIR}/app/state_machine

    ${CMAKE_CURRENT_SOURCE_DIR}/bsp
    ${CMAKE_CURRENT_SOURCE_DIR}/config

    ${CMAKE_CURRENT_SOURCE_DIR}/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/can
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/uart

    ${CMAKE_CURRENT_SOURCE_DIR}/modules
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/common
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/control
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/filter
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/ins
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/chassis
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/gimbal
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/shoot
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/aim
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/log
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/motor
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/power
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/protocol
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/protocol/referee
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/protocol/vision
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/terrain
)

# -----------------------------------------------------------------------------
#  源文件
#  每加一个 .c 就在这里加一行（保持显式，不 glob）
#
#  用 OBJECT 库而不是直接塞进可执行目标，是为了让 -Wextra -Werror
#  只作用于自写代码：CubeMX / HAL 生成物不受影响，升级固件库时不会被历史警告卡住。
# -----------------------------------------------------------------------------
set(FW_SOURCES
    bsp/board.c

    drivers/uart/uart_drv.c
    drivers/can/can_drv.c

    modules/common/crc.c

    modules/protocol/referee/frame.c
    modules/protocol/vision/vision_proto.c

    modules/log/log.c

    modules/protocol/referee/decode.c
    modules/protocol/referee/state.c

    modules/filter/ramp.c
    modules/filter/lpf.c
    modules/control/pid.c
    modules/power/power_model.c

    modules/gimbal/dual_yaw.c
    modules/gimbal/ballistics.c

    modules/shoot/shoot.c

    modules/motor/motor.c
    modules/motor/motor_mgr.c
    modules/motor/motor_dji.c
    modules/motor/motor_dm.c
    modules/motor/motor_drrobot.c

    config/motor_config.c

    app/state_machine/sm_core.c
    app/state_machine/sm_sentry.c

    app/main_app.c
    app/diagnostics/fault.c
)

add_library(fw OBJECT ${FW_SOURCES})

target_include_directories(fw PRIVATE ${FW_INCLUDE_DIRS})

# HAL 的头文件路径与宏必须显式给到 OBJECT 库，否则找不到 stm32f4xx.h / SCB
target_include_directories(fw PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/Inc
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include
)

target_compile_definitions(fw PRIVATE
    USE_HAL_DRIVER
    STM32F407xx
)

target_compile_options(fw PRIVATE -Wextra -Werror)

# 把编译好的对象塞进主固件目标
target_sources(${CMAKE_PROJECT_NAME} PRIVATE $<TARGET_OBJECTS:fw>)

# CubeMX 生成物（Core/Src/*.c）也要能 include 我们的头文件，
# 例如 stm32f4xx_it.c 里的 #include "fault.h"
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${FW_INCLUDE_DIRS})

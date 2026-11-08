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
#  源文件
#  每加一个 .c 就在这里加一行（保持显式，不 glob）
# -----------------------------------------------------------------------------
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    bsp/board.c

    app/main_app.c
)

# -----------------------------------------------------------------------------
#  头文件路径
# -----------------------------------------------------------------------------
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}/generated

    ${CMAKE_CURRENT_SOURCE_DIR}/app
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp
    ${CMAKE_CURRENT_SOURCE_DIR}/config
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/modules
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/common
)

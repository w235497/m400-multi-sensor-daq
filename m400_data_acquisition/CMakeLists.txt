cmake_minimum_required(VERSION 3.5)
project(m400_data_acquisition C)

# 说明：本工程在妙算3上原生编译（gcc 即 aarch64），避免交叉编译产生的 glibc 版本不兼容。
# 因此这里不强制指定 aarch64-linux-gnu-gcc 交叉编译器，使用系统默认 gcc。
set(CMAKE_C_FLAGS "-pthread -std=gnu99")
set(CMAKE_CXX_FLAGS "-std=c++11 -pthread")
set(CMAKE_EXE_LINKER_FLAGS "-pthread")
add_definitions(-D_GNU_SOURCE)

if (NOT USE_SYSTEM_ARCH)
    add_definitions(-DSYSTEM_ARCH_LINUX)
endif ()

add_definitions(-DPLATFORM_ARCH_aarch64=1)

set(PACKAGE_NAME payloadsdk)
# aarch64 静态库所在目录名
set(TOOLCHAIN_NAME aarch64-linux-gnu-gcc)

# 复用官方 sample_c 的公共 osal 与 manifold3 的 hal（USB bulk）
file(GLOB_RECURSE MODULE_COMMON_SRC ../samples/sample_c/platform/linux/common/*.c)
file(GLOB_RECURSE MODULE_HAL_SRC ../samples/sample_c/platform/linux/manifold3/hal/*.c)
file(GLOB_RECURSE MODULE_APP_SRC application/*.c)

include_directories(../psdk_lib/api_headers)
include_directories(../samples/sample_c/platform/linux/common)
include_directories(application)
include_directories(../samples/sample_c/platform/linux/manifold3/hal)
# utils/util_misc.h 在 module_sample 下（main.c 与 common/monitor/sys_monitor.c 都要用）
include_directories(../samples/sample_c/module_sample)

include_directories(../psdk_lib/include)
link_directories(../psdk_lib/lib/${TOOLCHAIN_NAME})
link_libraries(${CMAKE_CURRENT_LIST_DIR}/../psdk_lib/lib/${TOOLCHAIN_NAME}/lib${PACKAGE_NAME}.a)

if (NOT EXECUTABLE_OUTPUT_PATH)
    set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR}/bin)
endif ()

add_executable(${PROJECT_NAME}
        ${MODULE_APP_SRC}
        ${MODULE_COMMON_SRC}
        ${MODULE_HAL_SRC})

target_link_libraries(${PROJECT_NAME} m dl)
cmake_minimum_required(VERSION 3.15)
project(auto_rudder_control C CXX)

# 算法库已移植为 C99 header-only；tests 仍为 C++17
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

option(AR_BUILD_TESTS "Build GoogleTest unit tests" ON)
option(AR_BUILD_SIM    "Build closed-loop simulation"  ON)
option(AR_BUILD_TOOLS  "Build debug/commissioning tools" ON)

# 算法库为 header-only，作为 INTERFACE 库供 tests/sim 复用
add_library(ar_headers INTERFACE)
target_include_directories(ar_headers INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(ar_headers INTERFACE
    $<$<AND:$<CONFIG:Debug>,$<COMPILE_LANG_AND_ID:CXX,GNU,Clang,AppleClang>>:-Wall -Wextra -Wpedantic>
    $<$<AND:$<CONFIG:Debug>,$<COMPILE_LANG_AND_ID:C,GNU,Clang,AppleClang>>:-Wall -Wextra -Wpedantic>)

# C 侧数学库：C++ 标准库会隐式带入 libm，纯 C 可执行目标需显式链接
include(CheckLibraryExists)
check_library_exists(m sqrt "" AR_HAVE_LIB_M)

if(AR_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(AR_BUILD_SIM)
    add_subdirectory(sim)
endif()

if(AR_BUILD_TOOLS)
    add_subdirectory(tools)
endif()

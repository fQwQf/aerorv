cmake_minimum_required(VERSION 3.16)
project(aerovm_vendor_soc_plugin C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include/aerovm_plugin.h")
    set(AEROVM_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/include" CACHE PATH "Path to aerovm_plugin.h")
else()
    set(AEROVM_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../include" CACHE PATH "Path to aerovm_plugin.h")
endif()

add_library(vendor_soc_plugin MODULE src/vendor_soc_plugin.c)
target_include_directories(vendor_soc_plugin PRIVATE "${AEROVM_INCLUDE_DIR}")
set_target_properties(vendor_soc_plugin PROPERTIES PREFIX "")

if(MSVC)
    target_compile_options(vendor_soc_plugin PRIVATE /W4 /O2)
else()
    target_compile_options(vendor_soc_plugin PRIVATE -Wall -Wextra -O3)
endif()

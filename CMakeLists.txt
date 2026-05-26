cmake_minimum_required(VERSION 3.19)

project(NewDDSSystem LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_EXTENSIONS OFF)

if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 87)
endif()

find_package(Threads REQUIRED)

add_compile_definitions(NEW_SYSTEM_PROJECT_ROOT=\"${CMAKE_CURRENT_SOURCE_DIR}\")

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(platform)
include(thirdparty)
include(activity_macros)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/output/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/output/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/output/lib)

add_subdirectory(submodules/fastddsser)
add_subdirectory(submodules/protoser)

if(TARGET fastddsser)
    add_library(newsys_fastddsser ALIAS fastddsser)
endif()

if(TARGET protoser)
    add_library(newsys_protoser ALIAS protoser)
endif()

add_subdirectory(src)

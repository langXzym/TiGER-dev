cmake_minimum_required(VERSION 3.11)

project(Integration C CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(UNIX)
    set(CMAKE_C_COMPILER mpicc)
    set(CMAKE_CXX_COMPILER mpicxx)
endif()

if(MSVC)
    # Disable all warnings for MSVC
    add_compile_options(/W0)
    add_compile_options(/Z7)
    add_compile_options(/utf-8)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /Z7")
elseif(CMAKE_COMPILER_IS_GNUCC OR CMAKE_COMPILER_IS_GNUCXX)
    # Disable all warnings for GNU compilers
    add_compile_options(-w)
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    # Disable all warnings for Clang
    add_compile_options(-Wno-all)
endif()


include(${CMAKE_SOURCE_DIR}/cmake/test_turbomachinery.cmake)
include(${CMAKE_SOURCE_DIR}/cmake/test_aerodynamic.cmake)
include(${CMAKE_SOURCE_DIR}/cmake/test_ship.cmake)
include(${CMAKE_SOURCE_DIR}/cmake/test_base_remesh.cmake)
include(${CMAKE_SOURCE_DIR}/cmake/test_dedup.cmake)
include(${CMAKE_SOURCE_DIR}/cmake/test_surface_mesh_api.cmake)
include(${CMAKE_SOURCE_DIR}/cmake/test_surface_mesh.cmake)

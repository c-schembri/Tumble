# Uses Tumble the way a game does, and checks that it leaves the settings of its parent alone.
cmake_minimum_required(VERSION 3.25)
project(tumble_subproject LANGUAGES CXX)

# CMake itself may have chosen one.
set(own_build_type "${CMAKE_BUILD_TYPE}")
add_subdirectory("${TUMBLE_SOURCE}" tumble)

if(NOT "${CMAKE_BUILD_TYPE}" STREQUAL "${own_build_type}" OR DEFINED CACHE{CMAKE_INSTALL_LIBDIR} OR TUMBLE_INSTALL)
  message(FATAL_ERROR "Tumble changed the build type or added install rules")
endif()
if(NOT TARGET tumble::tumble)
  message(FATAL_ERROR "Tumble has no target")
endif()

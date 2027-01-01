cmake_minimum_required(VERSION 3.25)
project(tumble VERSION 0.3.0 LANGUAGES CXX)

if(MSVC)
  string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  set(CMAKE_VS_GLOBALS "VcpkgEnabled=false;VcpkgApplocalDeps=false")
endif()

get_property(TUMBLE_MULTI_CONFIG GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT TUMBLE_MULTI_CONFIG)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

option(TUMBLE_AVX2 "Compile for AVX2 and FMA. Turn off for older or non-x86 processors" ON)
option(TUMBLE_INSTALL "Add install rules" ${PROJECT_IS_TOP_LEVEL})
option(TUMBLE_BUILD_TESTS "Build correctness tests" OFF)
option(TUMBLE_BUILD_BENCHMARKS "Build benchmarks" OFF)
option(TUMBLE_BUILD_EXAMPLES "Build examples" OFF)
option(TUMBLE_ENABLE_ASAN "Instrument Tumble and consumers with AddressSanitizer (use Release)" OFF)
set(TUMBLE_RP3D_DIR "" CACHE PATH "ReactPhysics3D source tree to benchmark against")
set(TUMBLE_RP3D_LIB "" CACHE FILEPATH "Prebuilt ReactPhysics3D library")
set(TUMBLE_JOLT_DIR "" CACHE PATH "Jolt Physics source tree to benchmark against")

include(development/build/TumbleTarget.cmake)
find_package(Threads REQUIRED)

# The check of the processor has to run on every processor, so it gets no flags for AVX2.
add_library(tumble_cpu OBJECT src/core/cpu.cpp)
tumble_configure_target(tumble_cpu)
target_compile_features(tumble_cpu PRIVATE cxx_std_23)
target_include_directories(tumble_cpu PRIVATE include)
set_target_properties(tumble_cpu PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(NOT TUMBLE_AVX2)
  target_compile_definitions(tumble_cpu PRIVATE TUMBLE_FORCE_SCALAR)
endif()

add_library(tumble
  src/contacts/box_contact.cpp
  src/contacts/convex_contact.cpp
  src/contacts/hull_contact.cpp
  src/contacts/manifold.cpp
  src/contacts/round_contact.cpp
  src/contacts/surface_contact.cpp
  src/contacts/triangle_batch.cpp
  src/core/contract.cpp
  src/core/job_pool.cpp
  src/core/memory.cpp
  src/core/tree.cpp
  src/core/trigonometry.cpp
  src/core/wide_tree.cpp
  src/geometry/distance.cpp
  src/geometry/extents.cpp
  src/geometry/gjk.cpp
  src/geometry/height_field.cpp
  src/geometry/hull_builder.cpp
  src/geometry/hull_data.cpp
  src/geometry/mass_properties.cpp
  src/geometry/mesh.cpp
  src/geometry/mesh_hierarchy.cpp
  src/geometry/raycast.cpp
  src/geometry/segment_box.cpp
  src/geometry/shape.cpp
  src/geometry/shape_cast.cpp
  src/geometry/small_hull.cpp
  src/geometry/surface_raycast.cpp
  src/geometry/volume_integrals.cpp
  src/solver/body_solver.cpp
  src/solver/contact_solver.cpp
  src/solver/joint_setup.cpp
  src/solver/joint_solver.cpp
  src/solver/solve.cpp
  src/world/bodies.cpp
  src/world/body_handle.cpp
  src/world/broad_phase.cpp
  src/world/character.cpp
  src/world/collider_handle.cpp
  src/world/colliders.cpp
  src/world/constraint_graph.cpp
  src/world/contact_events.cpp
  src/world/contacts.cpp
  src/world/continuous.cpp
  src/world/debug_lines.cpp
  src/world/inertia.cpp
  src/world/joint_handle.cpp
  src/world/joints.cpp
  src/world/motion.cpp
  src/world/narrow_phase.cpp
  src/world/pair_map.cpp
  src/world/queries.cpp
  src/world/sleep.cpp
  src/world/step.cpp
  src/world/surroundings.cpp
  src/world/world.cpp
  $<TARGET_OBJECTS:tumble_cpu>)
add_library(tumble::tumble ALIAS tumble)
tumble_configure_target(tumble)
tumble_use_internals(tumble)
target_compile_features(tumble PUBLIC cxx_std_23)
target_include_directories(tumble PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/umbrella>)
target_link_libraries(tumble PUBLIC Threads::Threads)

if(TUMBLE_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
if(TUMBLE_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
if(TUMBLE_BUILD_BENCHMARKS)
  add_subdirectory(benchmarks)
endif()

if(TUMBLE_INSTALL)
  include(GNUInstallDirs)
  target_include_directories(tumble PUBLIC
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/tumble-umbrella>)
  install(TARGETS tumble EXPORT tumbleTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
  install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  install(DIRECTORY umbrella/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/tumble-umbrella)
  install(EXPORT tumbleTargets NAMESPACE tumble:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/tumble)
  install(FILES LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/licenses/tumble)
  install(FILES development/build/tumbleConfig.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/tumble)
endif()

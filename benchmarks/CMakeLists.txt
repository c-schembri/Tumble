add_executable(tumble_bench
  body_access.cpp
  contact_pairs.cpp
  harness.cpp
  joints.cpp
  lifecycle.cpp
  main.cpp
  queries.cpp
  scene.cpp
  scenes.cpp
  zone.cpp)
tumble_configure_target(tumble_bench)
target_link_libraries(tumble_bench PRIVATE tumble::tumble)

# Prints what the library does next to what physics expects.
add_executable(tumble_accuracy accuracy/tumble.cpp)
tumble_configure_target(tumble_accuracy)
target_link_libraries(tumble_accuracy PRIVATE tumble::tumble)

if(TUMBLE_RP3D_DIR AND TUMBLE_RP3D_LIB)
  target_compile_definitions(tumble_bench PRIVATE TUMBLE_BENCHMARK_RP3D=1)
  target_include_directories(tumble_bench SYSTEM PRIVATE "${TUMBLE_RP3D_DIR}/include")
  target_link_libraries(tumble_bench PRIVATE "${TUMBLE_RP3D_LIB}")

  # The same scenes as tumble_accuracy.
  add_executable(rp3d_accuracy accuracy/rp3d.cpp)
  target_compile_features(rp3d_accuracy PRIVATE cxx_std_23)
  tumble_configure_target(rp3d_accuracy)
  target_include_directories(rp3d_accuracy SYSTEM PRIVATE "${TUMBLE_RP3D_DIR}/include")
  target_link_libraries(rp3d_accuracy PRIVATE "${TUMBLE_RP3D_LIB}")
endif()

if(TUMBLE_JOLT_DIR)
  set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
  set(PROFILER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
  set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF CACHE BOOL "" FORCE)
  set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "" FORCE)
  set(ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
  add_subdirectory("${TUMBLE_JOLT_DIR}/Build" jolt EXCLUDE_FROM_ALL SYSTEM)
  target_sources(tumble_bench PRIVATE jolt_engine.cpp)
  target_compile_definitions(tumble_bench PRIVATE TUMBLE_BENCHMARK_JOLT=1)
  target_link_libraries(tumble_bench PRIVATE Jolt)
endif()

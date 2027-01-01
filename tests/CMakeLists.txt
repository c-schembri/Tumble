include(FetchContent)
set(DOCTEST_NO_INSTALL ON CACHE BOOL "" FORCE)
FetchContent_Declare(doctest GIT_REPOSITORY https://github.com/doctest/doctest.git
  GIT_TAG 1da23a3e8119ec5cce4f9388e91b065e20bf06f5)
FetchContent_MakeAvailable(doctest)

add_executable(tumble_tests
  bodies.cpp
  characters.cpp
  contacts.cpp
  continuous.cpp
  distance.cpp
  dynamics.cpp
  events.cpp
  joints.cpp
  main.cpp
  math.cpp
  mass_properties.cpp
  queries.cpp
  raycasts.cpp
  robustness.cpp
  shapes.cpp
  sleeping.cpp
  stacking.cpp
  support.cpp
  tree.cpp)
tumble_configure_target(tumble_tests)
tumble_use_internals(tumble_tests)
target_compile_definitions(tumble_tests PRIVATE
  DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS
  DOCTEST_CONFIG_USE_STD_HEADERS)
target_link_libraries(tumble_tests PRIVATE tumble::tumble doctest::doctest)
add_test(NAME tumble_tests COMMAND tumble_tests)
set_tests_properties(tumble_tests PROPERTIES TIMEOUT 180)

# The AddressSanitizer runtime of MSVC lies next to the compiler.
set(TUMBLE_TEST_ENVIRONMENT)
if(TUMBLE_ENABLE_ASAN AND MSVC)
  get_filename_component(TUMBLE_COMPILER_BIN "${CMAKE_CXX_COMPILER}" DIRECTORY)
  set(TUMBLE_TEST_ENVIRONMENT "PATH=path_list_prepend:${TUMBLE_COMPILER_BIN}")
endif()
set_tests_properties(tumble_tests PROPERTIES ENVIRONMENT_MODIFICATION "${TUMBLE_TEST_ENVIRONMENT}")

# Every public header compiles on its own, with the settings of a consumer.
file(GLOB TUMBLE_PUBLIC_HEADERS RELATIVE "${PROJECT_SOURCE_DIR}/include" CONFIGURE_DEPENDS
  "${PROJECT_SOURCE_DIR}/include/tumble/*.hpp")
set(TUMBLE_HEADER_SOURCES)
foreach(header IN LISTS TUMBLE_PUBLIC_HEADERS ITEMS tumble)
  string(MAKE_C_IDENTIFIER "${header}" name)
  set(source "${CMAKE_CURRENT_BINARY_DIR}/headers/${name}.cpp")
  file(CONFIGURE OUTPUT "${source}" CONTENT "#include <${header}>\n")
  list(APPEND TUMBLE_HEADER_SOURCES "${source}")
endforeach()
add_library(tumble_headers OBJECT ${TUMBLE_HEADER_SOURCES})
target_link_libraries(tumble_headers PRIVATE tumble::tumble)

# Broken contracts abort with a message that names the mistake.
add_executable(tumble_contracts contracts.cpp)
tumble_configure_target(tumble_contracts)
target_link_libraries(tumble_contracts PRIVATE tumble::tumble)
function(tumble_contract_test name message)
  add_test(NAME tumble_contract_${name} COMMAND tumble_contracts ${name})
  set_tests_properties(tumble_contract_${name} PROPERTIES
    PASS_REGULAR_EXPRESSION "Tumble contract: ${message}"
    ENVIRONMENT_MODIFICATION "${TUMBLE_TEST_ENVIRONMENT}"
    TIMEOUT 30)
endfunction()
tumble_contract_test(empty_handle "an empty or destroyed Body handle was used")
tumble_contract_test(destroyed_body "an empty or destroyed Body handle was used")
tumble_contract_test(destroyed_collider "an empty or destroyed Collider handle was used")
tumble_contract_test(other_world "a Body belongs to another world")
tumble_contract_test(same_body "a joint needs two different bodies")
tumble_contract_test(change_during_step "a world cannot be modified during step")
tumble_contract_test(negative_radius "the radius of a sphere must be positive and finite")
tumble_contract_test(nan_radius "the radius of a sphere must be positive and finite")
tumble_contract_test(flat_box "the half extents of a box must be positive and finite")
tumble_contract_test(negative_mass "a mass must be positive and finite")
tumble_contract_test(contact_of_surface "for_each_contact.. needs a convex shape")
tumble_contract_test(nan_step "a step must take a finite time that is not negative")
tumble_contract_test(out_of_memory "out of memory")
tumble_contract_test(default_handler "an empty or destroyed Body handle was used")
tumble_contract_test(failing_handler "an empty or destroyed Body handle was used")

# What these print in place of the default message.
tumble_contract_test(handler "")
tumble_contract_test(out_of_memory_handler "")
tumble_contract_test(memory_hooks "")
set_tests_properties(tumble_contract_handler PROPERTIES
  PASS_REGULAR_EXPRESSION "handled: an empty or destroyed Body handle was used, [^\n]+:[1-9][0-9]*[\r\n]+aborted")
set_tests_properties(tumble_contract_out_of_memory_handler PROPERTIES
  PASS_REGULAR_EXPRESSION "handled: out of memory, [^\n]+:[1-9][0-9]*[\r\n]+aborted")
set_tests_properties(tumble_contract_memory_hooks PROPERTIES
  PASS_REGULAR_EXPRESSION "all memory came from the hooks"
  FAIL_REGULAR_EXPRESSION "allocated without the hooks")

# Configures a project that contains Tumble.
add_test(NAME tumble_subproject COMMAND "${CMAKE_COMMAND}" --fresh
  -S "${CMAKE_CURRENT_SOURCE_DIR}/subproject" -B "${CMAKE_CURRENT_BINARY_DIR}/subproject"
  -G "${CMAKE_GENERATOR}" -A "${CMAKE_GENERATOR_PLATFORM}" -T "${CMAKE_GENERATOR_TOOLSET}"
  "-DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}" "-DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}"
  "-DTUMBLE_SOURCE=${PROJECT_SOURCE_DIR}")
set_tests_properties(tumble_subproject PROPERTIES TIMEOUT 120)

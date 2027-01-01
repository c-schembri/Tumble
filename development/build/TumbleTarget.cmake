# Warnings and the no-exceptions build of Tumble's own targets. Consumers keep their own settings.
function(tumble_configure_target target)
  # Compilers may fuse a * b + c into one operation, and each does it in other places. Results would depend on them.
  if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND MSVC)
    target_compile_options(${target} PRIVATE /clang:-ffp-contract=off)
  elseif(NOT MSVC)
    target_compile_options(${target} PRIVATE -ffp-contract=off)
  endif()

  if(MSVC)
    # C4324 reports the padding that alignas asks for.
    target_compile_options(${target} PRIVATE /W4 /permissive- /EHs-c- /wd4324)
    target_compile_definitions(${target} PRIVATE _HAS_EXCEPTIONS=0)
    if(TUMBLE_ENABLE_ASAN)
      target_compile_options(${target} PUBLIC /fsanitize=address /Z7)
    endif()
  else()
    target_compile_options(${target} PRIVATE
      -Wall -Wextra -Wpedantic -Wno-missing-field-initializers -fno-exceptions)
    if(TUMBLE_ENABLE_ASAN)
      target_compile_options(${target} PUBLIC -fsanitize=address)
      target_link_options(${target} PUBLIC -fsanitize=address)
    endif()
  endif()
endfunction()

# Lets a target include the headers in src/. They need the same instruction set as the library.
function(tumble_use_internals target)
  target_include_directories(${target} PRIVATE ${PROJECT_SOURCE_DIR}/src)
  if(NOT TUMBLE_AVX2)
    target_compile_definitions(${target} PRIVATE TUMBLE_FORCE_SCALAR)
  elseif(MSVC)
    target_compile_options(${target} PRIVATE /arch:AVX2)
  else()
    target_compile_options(${target} PRIVATE -mavx2 -mfma)
  endif()
endfunction()

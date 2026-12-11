cmake_minimum_required(VERSION 3.25)

project(Quanta VERSION 0.9.0 LANGUAGES CXX)

# Only when Quanta is the top-level project: a project that includes it keeps its own configurations.
if(PROJECT_IS_TOP_LEVEL)
    set(CMAKE_CONFIGURATION_TYPES "Debug;Release;Profile" CACHE STRING "Configurations for multi-config generators" FORCE)
endif()

if(MSVC)
    string(REPLACE "/Ob2" "/Ob3" CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE}")
endif()

set(CMAKE_CXX_FLAGS_PROFILE "${CMAKE_CXX_FLAGS_RELEASE}")
set(CMAKE_EXE_LINKER_FLAGS_PROFILE "${CMAKE_EXE_LINKER_FLAGS_RELEASE}")
set(CMAKE_SHARED_LINKER_FLAGS_PROFILE "${CMAKE_SHARED_LINKER_FLAGS_RELEASE}")
set(CMAKE_C_FLAGS_PROFILE "${CMAKE_C_FLAGS_RELEASE}")
set(CMAKE_STATIC_LINKER_FLAGS_PROFILE "${CMAKE_STATIC_LINKER_FLAGS_RELEASE}")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(QUANTA_BUILD_SAMPLES "Build the demo app (needs raylib)" ${PROJECT_IS_TOP_LEVEL})
option(QUANTA_BUILD_TESTS   "Build the unit tests" ${PROJECT_IS_TOP_LEVEL})

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

set(QUANTA_SIMD "avx2" CACHE STRING "SIMD instruction set on x64: scalar, sse4, avx2 or avx512")
set_property(CACHE QUANTA_SIMD PROPERTY STRINGS scalar sse4 avx2 avx512)

# Static by default. Follows BUILD_SHARED_LIBS when the including project sets it.
option(QUANTA_BUILD_SHARED "Build Quanta as a shared library" ${BUILD_SHARED_LIBS})

add_subdirectory(Quanta)

if(QUANTA_BUILD_TESTS)
    enable_testing()
    add_subdirectory(Tests)
endif()

if(QUANTA_BUILD_SAMPLES)
    add_subdirectory(Samples)
    set_property(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY VS_STARTUP_PROJECT QuantaSamples)
endif()
file(GLOB_RECURSE QUANTA_SOURCES CONFIGURE_DEPENDS
    src/*.h
    src/*.cpp
)

source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR}/src FILES ${QUANTA_SOURCES})

if(QUANTA_BUILD_SHARED)
    add_library(Quanta SHARED ${QUANTA_SOURCES})
else()
    add_library(Quanta STATIC ${QUANTA_SOURCES})
endif()

# ---- SIMD level ----
# The instruction set flags live on their own interface target: Quanta links it privately (users of the
# library don't inherit the flags), and the tests link it too, so they see the same SIMD headers as the engine.
set(QUANTA_SIMD_LEVELS scalar sse4 avx2 avx512)
if(NOT QUANTA_SIMD IN_LIST QUANTA_SIMD_LEVELS)
    message(FATAL_ERROR "QUANTA_SIMD must be one of: ${QUANTA_SIMD_LEVELS} (got '${QUANTA_SIMD}')")
endif()

add_library(QuantaSimd INTERFACE)

string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" QUANTA_CPU)
if(QUANTA_SIMD STREQUAL "scalar")
    target_compile_definitions(QuantaSimd INTERFACE QT_SIMD_FORCE_SCALAR)
elseif(QUANTA_CPU MATCHES "amd64|x86_64")
    if(QUANTA_SIMD STREQUAL "sse4")
        if(NOT MSVC)
            target_compile_options(QuantaSimd INTERFACE -msse4.1)
        endif()
    elseif(QUANTA_SIMD STREQUAL "avx2")
        if(MSVC)
            target_compile_options(QuantaSimd INTERFACE /arch:AVX2)
        else()
            target_compile_options(QuantaSimd INTERFACE -mavx2 -mfma)
        endif()
    elseif(QUANTA_SIMD STREQUAL "avx512")
        if(MSVC)
            target_compile_options(QuantaSimd INTERFACE /arch:AVX512)
        else()
            target_compile_options(QuantaSimd INTERFACE -mavx512f -mavx512vl -mavx512bw -mavx512dq -mfma)
        endif()
    endif()
endif()

target_link_libraries(Quanta PRIVATE QuantaSimd)

# ---- Includes and definitions ----
target_include_directories(Quanta PUBLIC src)

# QT_SHARED tells the headers to import (users) or export (QT_BUILD_DLL, the library itself) the API.
target_compile_definitions(Quanta
    PRIVATE
        $<$<BOOL:${QUANTA_BUILD_SHARED}>:QT_BUILD_DLL>
    PUBLIC
        $<$<BOOL:${QUANTA_BUILD_SHARED}>:QT_SHARED>
        $<$<PLATFORM_ID:Windows>:QT_PLATFORM_WINDOWS>
        $<$<CONFIG:Debug>:QT_DEBUG>
        $<$<CONFIG:Debug>:QT_ENABLE_DIAGNOSTICS>
        $<$<CONFIG:Release>:QT_RELEASE>
        $<$<CONFIG:Profile>:QT_PROFILE>
)

if(MSVC)
    target_compile_options(Quanta PRIVATE
        /W3
        /MP
        "$<$<CONFIG:Release,Profile>:/Ob3;/GS-;/Oi>"
    )
endif()

# ---- Link-time optimization (skipped where the compiler doesn't support it) ----
include(CheckIPOSupported)
check_ipo_supported(RESULT QUANTA_IPO_SUPPORTED OUTPUT QUANTA_IPO_ERROR)

if(QUANTA_IPO_SUPPORTED)
    set_target_properties(Quanta PROPERTIES
        INTERPROCEDURAL_OPTIMIZATION_RELEASE ON
        INTERPROCEDURAL_OPTIMIZATION_PROFILE ON
    )
else()
    message(STATUS "Quanta: link-time optimization not available: ${QUANTA_IPO_ERROR}")
endif()
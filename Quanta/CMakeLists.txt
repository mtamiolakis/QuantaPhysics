file(GLOB_RECURSE QUANTA_SOURCES CONFIGURE_DEPENDS
    src/*.h
    src/*.cpp
)

source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR}/src FILES ${QUANTA_SOURCES})

add_library(Quanta SHARED ${QUANTA_SOURCES})

set(QUANTA_SIMD_LEVELS scalar sse4 avx2 avx512)
if(NOT QUANTA_SIMD IN_LIST QUANTA_SIMD_LEVELS)
    message(FATAL_ERROR "QUANTA_SIMD must be one of: ${QUANTA_SIMD_LEVELS} (got '${QUANTA_SIMD}')")
endif()

string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" QUANTA_CPU)
if(QUANTA_CPU MATCHES "amd64|x86_64")

if(QUANTA_SIMD STREQUAL "scalar")
        target_compile_definitions(Quanta PRIVATE QT_SIMD_FORCE_SCALAR)
    elseif(QUANTA_SIMD STREQUAL "sse4")
        if(NOT MSVC)
            target_compile_options(Quanta PRIVATE -msse4.1)
        endif()
    elseif(QUANTA_SIMD STREQUAL "avx2")
        if(MSVC)
            target_compile_options(Quanta PRIVATE /arch:AVX2)
        else()
            target_compile_options(Quanta PRIVATE -mavx2 -mfma)
        endif()
    elseif(QUANTA_SIMD STREQUAL "avx512")
        if(MSVC)
            target_compile_options(Quanta PRIVATE /arch:AVX512)
        else()
            target_compile_options(Quanta PRIVATE -mavx512f -mavx512vl -mavx512bw -mavx512dq -mfma)
        endif()
    endif()
endif()

target_include_directories(Quanta PUBLIC src)

target_compile_definitions(Quanta
    PRIVATE
        QT_BUILD_DLL
    PUBLIC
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

# To not break build if unsupported IPO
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
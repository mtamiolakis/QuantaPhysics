include(FetchContent)

FetchContent_Declare(
    doctest
    GIT_REPOSITORY https://github.com/doctest/doctest.git
    GIT_TAG        v2.5.3
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(doctest)

file(GLOB_RECURSE QUANTA_TEST_SOURCES CONFIGURE_DEPENDS
    src/*.h
    src/*.cpp
)

add_executable(QuantaTests ${QUANTA_TEST_SOURCES})
source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR}/src FILES ${QUANTA_TEST_SOURCES})

target_include_directories(QuantaTests PRIVATE src)
target_compile_definitions(QuantaTests PRIVATE QUANTA_TEST_RESOURCES="${CMAKE_CURRENT_SOURCE_DIR}/resources/")

# QuantaSimd: the same instruction set flags as the engine, so tests of the SIMD headers run at the engine's width.
target_link_libraries(QuantaTests PRIVATE Quanta QuantaSimd doctest::doctest)

if(MSVC)
    target_compile_options(QuantaTests PRIVATE /W3 /MP)
endif()

include(${doctest_SOURCE_DIR}/scripts/cmake/doctest.cmake)
doctest_discover_tests(QuantaTests)
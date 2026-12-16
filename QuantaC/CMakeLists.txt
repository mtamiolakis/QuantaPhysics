enable_language(C)

file(GLOB_RECURSE QUANTAC_SOURCES CONFIGURE_DEPENDS
    include/*.h
    src/*.h
    src/*.cpp
)

source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR} FILES ${QUANTAC_SOURCES})

# Always shared: one DLL with the whole engine inside, exporting only C functions.
add_library(QuantaC SHARED ${QUANTAC_SOURCES})

target_include_directories(QuantaC PUBLIC include PRIVATE src)
target_link_libraries(QuantaC PRIVATE Quanta)
target_compile_definitions(QuantaC PRIVATE QPH_BUILD_DLL)

# The engine ends up inside a shared library, so it must be position independent (Linux/macOS).
set_target_properties(Quanta PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(QUANTA_BUILD_SHARED)
    message(WARNING "QuantaC: the engine is shared too, so QuantaC needs the Quanta library next to it at runtime.")
endif()

if(MSVC)
    target_compile_options(QuantaC PRIVATE /W3 /MP)
endif()
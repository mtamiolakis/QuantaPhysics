add_library(Quanta SHARED
    src/Solver/Solver.cpp    
)

target_include_directories(Quanta
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# Generates QUANTA_EXPORTS define automatically when building this target
target_compile_definitions(Quanta PRIVATE QUANTA_BUILDING_DLL)

set_target_properties(Quanta PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VERSION 0.1.0
    SOVERSION 0
)
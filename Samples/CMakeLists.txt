include(FetchContent)

FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG        6.2
    GIT_SHALLOW    TRUE
)
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.92.7-docking
    GIT_SHALLOW    TRUE
)
FetchContent_Declare(
    rlimgui
    GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git
    GIT_TAG        Raylib_6_0
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(raylib imgui rlimgui)

add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
)
target_include_directories(imgui PUBLIC ${imgui_SOURCE_DIR})

add_library(rlImGui STATIC ${rlimgui_SOURCE_DIR}/rlImGui.cpp)
target_include_directories(rlImGui PUBLIC ${rlimgui_SOURCE_DIR})
target_link_libraries(rlImGui PUBLIC imgui raylib)


file(GLOB_RECURSE QUANTA_SAMPLES_SOURCES CONFIGURE_DEPENDS
    src/*.h
    src/*.cpp
)

add_executable(QuantaSamples ${QUANTA_SAMPLES_SOURCES})
source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR}/src FILES ${QUANTA_SAMPLES_SOURCES})

target_include_directories(QuantaSamples PRIVATE src)
target_link_libraries(QuantaSamples PRIVATE Quanta rlImGui)


if(MSVC)
    target_compile_options(QuantaSamples PRIVATE /W3 /MP)
endif()

# To make /resources work as expected
target_compile_definitions(QuantaSamples PRIVATE QUANTA_SAMPLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

set_target_properties(QuantaSamples PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
)
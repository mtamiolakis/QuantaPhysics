include(FetchContent)

FetchContent_Declare(
	glm
	GIT_REPOSITORY	https://github.com/g-truc/glm.git
	GIT_TAG 	8d1fd52e5ab5590e2c81768ace50c72bae28f2ed # 1.0.3
)

FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG        dbc56a87da87d973a9c5baa4e7438a9d20121d28 # v6.0
    GIT_SHALLOW    TRUE   # skip full history, faster clone
)

# Configure raylib's own CMake options BEFORE MakeAvailable pulls it in
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES    OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)  # link raylib statically into the exe
FetchContent_MakeAvailable(glm)

FetchContent_MakeAvailable(raylib)

add_executable(QuantaVisualizer
    src/main.cpp
)

target_link_libraries(QuantaVisualizer
    PRIVATE
        Quanta
        raylib
)

target_include_directories(QuantaVisualizer
    PRIVATE ${raylib_SOURCE_DIR}/src
)
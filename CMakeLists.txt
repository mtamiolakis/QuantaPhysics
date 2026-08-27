cmake_minimum_required(VERSION 3.15)
project(QuantaCPP LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Needed so shared libs export symbols cleanly on all platforms
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS OFF) # we'll do explicit export macros instead
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)

# Put all binaries in one place so the .dll/.so/.dylib sits next to the .exe
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

option(BUILD_DEMOS "Build the demo/visualizer app" ON)

add_subdirectory(Quanta)

if(BUILD_DEMOS)
    add_subdirectory(Visualizer)
endif()
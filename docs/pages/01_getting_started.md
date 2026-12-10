# Getting started {#getting_started}

[TOC]

## Requirements

- A C++17 compiler.
- CMake 3.25 or newer.
- An x64 CPU with AVX2. For older or newer CPUs, change `QUANTA_SIMD` (see @ref build_options).

## Adding %Quanta to your project

The easiest way is with CMake's FetchContent:

```cmake
include(FetchContent)

FetchContent_Declare(
    Quanta
    GIT_REPOSITORY https://github.com/MichalisTamiolakis/QuantaCPP.git
    GIT_TAG        v1.0.0
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(Quanta)

add_executable(MyGame main.cpp)
target_link_libraries(MyGame PRIVATE Quanta)
```

If you keep %Quanta's source in your repository instead, for example as a git submodule, add it with `add_subdirectory`:

```cmake
add_subdirectory(external/Quanta)
```

## Build options {#build_options}

Set these before `FetchContent_MakeAvailable` or `add_subdirectory`:

```cmake
set(QUANTA_SIMD sse4)
set(QUANTA_BUILD_SHARED ON)
```

- **`QUANTA_SIMD`**, default `avx2`: the SIMD instruction set, `scalar`, `sse4`, `avx2` or `avx512`. The target CPU must support it.
- **`QUANTA_BUILD_SHARED`**, default `OFF`: builds %Quanta as a shared library instead of a static one.
  Follows `BUILD_SHARED_LIBS` if it's set.
- **`QUANTA_BUILD_SAMPLES`**, default `ON` only when %Quanta is the top-level project. It builds the demo app, downloading all dependencies (raylib and Dear ImGui).
- **`QUANTA_BUILD_TESTS`**, default `ON` only when %Quanta is the top-level project. It builds the unit tests, downloading all dependencies (doctest).

### Debug and Release

Use the Release build for optimal performance.
Use the Debug build to validate allowed, but likely wrong simulation inputs with asserts and log warnings. 

## Your first simulation

To use Quanta you simply include the umbrella header `Quanta.h` which brings in all the neccessary classes and functions.
Everything is in the `Quanta` namespace, apart from math which are in `Quanta::Math` and collections which are usually used 
in more advanced simulations and are found in `Quanta::Collections`.

For your first simulation we will create a simple ball falling on a static cube used as floor.
In this simulation we use `using namespace Quanta;` and `using namespace Quanta::Math;` and so we
assume that the objects don't need additional namespace definition.

### Creating a World

All simulations begin with the creation of a `PhysicsWorld`. The world is a hub that stores and manages everything a simulation needs,
like bodies, joints, shapes and colliders. To create a world with the default configuration we simply do:

@snippet hello_world.cpp world

### Creating a Ground Box Collider

For the floor collider we will use a static box. Static collision objects in `Quanta` are colliders that have no parent body.
To create them use the following steps:

1. Define a shape (geometry), by creating a shape description.
2. Add the shape to the world.
3. Define a collider and its properties, by creating a collider description.
4. Add the collider to the world.

@snippet hello_world.cpp ground

### Creating a Rigidbody

For dynamic rigidbodies, in this case the falling ball, the process is as follows:

1. Define a rigidbody description.
2. Add the rigidbody to the world.
3. Define a shape (geometry), by creating a shape description.
4. Add the shape to the world.
5. Define a collider and its properties, attaching it to the rigidbody, by creating a collider description.
6. Add the collider to the world.

@snippet hello_world.cpp body


### Simulating

Step the world and read the ball's position.
Use a fixed time step for stable, repeatable results.

@snippet hello_world.cpp step

The whole program:

@include hello_world.cpp

## In a game loop

Frames don't last exactly the same time, so step the world a fixed number of times per elapsed time,
and keep the remainder for the next frame.

## Checking the version

If your application loads %Quanta as a shared library it didn't build with, check that the library matches the headers:

```cpp
if (!Quanta::IsLibraryVersionCompatible())
    std::printf("Quanta %s doesn't match these headers\n", Quanta::GetVersionString());
```

## Next steps

- Read @ref concepts to learn how the API fits together.
- Browse the [API Reference](topics.html) by feature.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/media/logo_wordmark_dark.svg">
    <img width="480" alt="Quanta" src="docs/media/logo_wordmark_light.svg">
  </picture>
</p>

<p align="center">
  <a href="https://github.com/mtamiolakis/QuantaPhysics/actions/workflows/tests.yml"><img alt="Tests" src="https://github.com/mtamiolakis/QuantaPhysics/actions/workflows/tests.yml/badge.svg?branch=main"></a>
  <a href="https://mtamiolakis.github.io/QuantaPhysics"><img alt="Docs" src="https://github.com/mtamiolakis/QuantaPhysics/actions/workflows/docs.yml/badge.svg?branch=main"></a>
  <a href="https://cla-assistant.io/mtamiolakis/QuantaPhysics"><img alt="CLA assistant" src="https://cla-assistant.io/readme/badge/mtamiolakis/QuantaPhysics"></a>
  <a href="LICENSE"><img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-blue"></a>
</p>

A multithreaded XPBD physics engine for games, written in C++17.
Quanta simulates rigidbodies, softbodies, cloth and ropes in a single world, and is built for large scenes.

<img width="49%" alt="pyramid" src="https://github.com/user-attachments/assets/63977d52-ebee-4ba9-929b-c850d6a00fe2" />
<img width="49%" alt="cloths_and_softbodies-ezgif com-video-to-webp-converter" src="https://github.com/user-attachments/assets/3d7180b3-2d00-4bc7-8c3d-f406c00eda3d" />

## Features

- **Rigidbodies** with spheres, boxes, capsules, convex hulls, triangle meshes and height fields.
- **Softbodies**: volumetric bodies from tetrahedral meshes, cloths and ropes, all interacting with each other and with rigidbodies.
- **Joints**: distance, fixed, ball, hinge and slider joints, with limits, motors and break thresholds.
- **Queries**: raycasts, shape casts and overlap tests.
- **Events**: contacts, triggers and joints passing their break threshold.
- **Forces**: explosions, fluid forces, buoyancy and force fields.
- Island Sleeping, gyroscopic torque, collision layers, surface materials and debug drawing.
- Multithreaded XPBD physics solver with SIMD support: SSE4, AVX2 and AVX-512 builds.

## Quick start

Add Quanta to your CMake project with FetchContent:

```cmake
include(FetchContent)

FetchContent_Declare(
    Quanta
    GIT_REPOSITORY https://github.com/mtamiolakis/QuantaPhysics.git
    GIT_TAG        v0.9.0
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(Quanta)

target_link_libraries(MyGame PRIVATE Quanta)
```

Drop a ball on a static floor:

```cpp
#include <Quanta.h>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    PhysicsWorld world;

    // A static floor: a collider with no body.
    ShapeHandle groundShape = world.AddBoxShape(BoxDescription(20.0f, 1.0f, 20.0f));
    world.AddCollider(ColliderDescription(groundShape, Pose(Vector3(0.0f, -0.5f, 0.0f), Quaternion::Identity())));

    // A 1 kg ball, 5 m above the floor.
    RigidbodyHandle ball = world.AddRigidbody(RigidbodyDescription::Dynamic(1.0f), Pose(Vector3(0.0f, 5.0f, 0.0f), Quaternion::Identity()));
    ShapeHandle ballShape = world.AddSphereShape(SphereDescription(0.5f));
    world.AddCollider(ColliderDescription(ball, ballShape, Pose::Identity()));

    for (int frame = 0; frame < 120; frame++)
        world.TimeStep(1.0f / 60.0f);

    const Vector3 position = world.GetRigidbodyRef(ball).GetPosition();
}
```

Requirements: a C++17 compiler, CMake 3.25 or newer, and an x64 CPU with AVX2 (set `QUANTA_SIMD` to `sse4` or `scalar` for older CPUs).
Refer to the [getting started guide](https://mtamiolakis.github.io/QuantaPhysics/getting_started.html) for build options and a step-by-step guide.

## Samples

The samples app has over 30 interactive demos, from stacking and ragdolls to cloth, jelly and water.
Build it from a clone of this repository:

```
git clone https://github.com/mtamiolakis/QuantaPhysics.git
cd QuantaPhysics
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

On Windows you can run one of these scripts instead of the two CMake commands:

- `build.bat` builds the engine, the tests and the samples in Release.
- `generate_vs_projects.bat` generates a Visual Studio solution in the `build` folder.

The samples app is `QuantaSamples`, in `build/bin` (`build/bin/Release` with Visual Studio). The first configure downloads raylib and Dear ImGui.
See the [samples page](https://mtamiolakis.github.io/QuantaPhysics/samples.html) for the controls and some videos.

## Documentation

- [Manual and API reference](https://mtamiolakis.github.io/QuantaPhysics/)
- [Performance guidelines](https://mtamiolakis.github.io/QuantaPhysics/performance.html)

## Status

Quanta is at version 0.9.0. The API may still change before 1.0.0, which will freeze it.
It's developed and tested on Windows with MSVC.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

Quanta is open-source under the [MIT License](LICENSE).

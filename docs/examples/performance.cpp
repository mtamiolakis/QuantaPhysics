#include <Quanta.h>

#include <chrono>
#include <cstdio>

using namespace Quanta;
using namespace Quanta::Math;

int main()
{
    //! [configuration]
    // The configuration is fixed for the world's lifetime.
    PhysicsWorldConfiguration config = PhysicsWorldConfiguration::Default();
    config.workerCount = 8;                           // Threads that run the step, counting the one calling TimeStep.
    config.initialRigidbodyAllocationSize = 10000;    // Reserve room up front, to avoid growing during play.
    //! [configuration]

    //! [substeps]
    // Start from Default(): it holds the recommended values.
    PhysicsWorldOptions options = PhysicsWorldOptions::Default();
    options.solverSubsteps = 8;    // Stiffer stacks and joints, at about twice the solver cost of the default 4.
    //! [substeps]

    PhysicsWorld world(config, options);

    //! [measure]
    // Time TimeStep alone, in a Release build, over many steps.
    const float dt = 1.0f / 60.0f;
    double totalMs = 0.0;

    for (int frame = 0; frame < 600; frame++)
    {
        const auto start = std::chrono::steady_clock::now();
        world.TimeStep(dt);
        const auto end = std::chrono::steady_clock::now();

        totalMs += std::chrono::duration<double, std::milli>(end - start).count();
    }

    std::printf("Average step: %.3f ms, sleeping bodies: %d\n", totalMs / 600.0, world.GetSleepingBodyCount());
    //! [measure]

    return 0;
}

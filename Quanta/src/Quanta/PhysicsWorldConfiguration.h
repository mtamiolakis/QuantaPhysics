#pragma once

#include <Quanta/JobSystem.h>

#include <algorithm>
#include <thread>

namespace Quanta
{
	// Configuration for a physics world, set once when the world is created.
	struct PhysicsWorldConfiguration
	{
		// RigidbodyOptions
		int initialRigidbodyAllocationSize;

		// Softbody Options
		int initialSoftbodyAllocationSize;

		// Multithreading
		int	workerCount;

		// User specified job-system for multithreaded tasks
		// If not set the default internal job system will be used.
		JobSystem jobSystem;

		static PhysicsWorldConfiguration Default()
		{
			PhysicsWorldConfiguration config;
			config.initialRigidbodyAllocationSize = 2048;

			config.initialSoftbodyAllocationSize = 16;

			// More than one CCD's cores slows the colour solve. Set workerCount, or use a custom job system, to tune this.
			config.workerCount = std::clamp((int)std::thread::hardware_concurrency() - 1, 1, 8);

			return config;
		}
	};
}
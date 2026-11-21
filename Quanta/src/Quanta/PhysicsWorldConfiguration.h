#pragma once

#include <Quanta/JobSystem.h>

#include <algorithm>
#include <thread>

namespace Quanta
{
	// Configuration for a physics world, set once when the world is created.
	struct PhysicsWorldConfigurationOptions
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

		static PhysicsWorldConfigurationOptions Default()
		{
			PhysicsWorldConfigurationOptions configurationOptions;
			configurationOptions.initialRigidbodyAllocationSize = 2048;

			configurationOptions.initialSoftbodyAllocationSize = 16;

			// One thread left for the OS. hardware_concurrency() is 0 when it can't tell: then single threaded.
			configurationOptions.workerCount = std::max(1, (int)std::thread::hardware_concurrency() - 1);

			return configurationOptions;
		}
	};
}
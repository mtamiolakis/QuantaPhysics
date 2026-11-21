#pragma once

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

		static PhysicsWorldConfiguration Default()
		{
			PhysicsWorldConfiguration opts;
			opts.initialRigidbodyAllocationSize = 2048;

			opts.initialSoftbodyAllocationSize = 16;

			// One thread left for the OS. hardware_concurrency() is 0 when it can't tell: then single threaded.
			opts.workerCount = std::max(1, (int)std::thread::hardware_concurrency() - 1);

			return opts;
		}
	};
}
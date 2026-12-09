#pragma once

#include <Quanta/JobSystem.h>

#include <algorithm>
#include <thread>

namespace Quanta
{
	/**
	 * @brief The settings a world is created with. They can't change afterwards. See PhysicsWorld::PhysicsWorld.
	 *
	 * Use PhysicsWorldConfiguration::Default() for the recommended default options.
	 * @ingroup World
	 */
	struct PhysicsWorldConfiguration
	{
		// RigidbodyOptions
		int initialRigidbodyAllocationSize;	///< How many rigidbodies to reserve room for. The world grows past it as needed.

		// Softbody Options
		int initialSoftbodyAllocationSize;	///< How many softbodies to reserve room for. The world grows past it as needed.

		// Multithreading
		int	workerCount;					///< How many threads run the step, including the one calling TimeStep.

		JobSystem jobSystem;				///< Your application's job system, to run the step's parallel work on. Leave it unset to use Quanta's own job system.

		/** @brief Gets the recommended configuration: room for 2048 rigidbodies and 16 softbodies, and one worker per hardware thread but one. */
		static PhysicsWorldConfiguration Default()
		{
			PhysicsWorldConfiguration config;
			config.initialRigidbodyAllocationSize = 2048;

			config.initialSoftbodyAllocationSize = 16;

			config.workerCount = (int)std::thread::hardware_concurrency() - 1;

			return config;
		}
	};
}
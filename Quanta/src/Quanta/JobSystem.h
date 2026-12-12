#pragma once

namespace Quanta
{
	/**
	 * @brief A piece of work Quanta gives to the job system. Call it with the `jobContext` it came with.
	 * @ingroup World
	 */
	using JobCallback = void(void* jobContext);

	/**
	 * @brief Schedules `job(jobContext)` to run exactly once, and returns a handle for FinishJobCallback.
	 *
	 * It may instead run the job right away and return `nullptr`: the finish callback isn't called for it then.
	 * @ingroup World
	 */
	using EnqueueJobCallback = void* (JobCallback* job, void* jobContext, void* userContext);

	/**
	 * @brief Waits until a job from EnqueueJobCallback is done. It should help run other jobs while it waits.
	 * @ingroup World
	 */
	using FinishJobCallback = void(void* userJob, void* userContext);

	/**
	 * @brief Runs the world's parallel work on your application's job system instead of Quanta's own threads.
	 *
	 * Set both callbacks, or neither to use Quanta's threads. Set PhysicsWorldConfiguration::workerCount to the most jobs
	 * that can run at once, counting the thread that calls PhysicsWorld::TimeStep.
	 * Don't call TimeStep from inside a job unless the finish callback can run other jobs or yield while it waits.
	 * @ingroup World
	 */
	struct JobSystem
	{
		EnqueueJobCallback* enqueueJob = nullptr;	///< Schedules a job.
		FinishJobCallback* finishJob = nullptr;		///< Waits for a job.
		void* userContext = nullptr;				///< Passed to both callbacks.

		// Whether the callbacks are set, or the world uses its own threads. Used by the thread pool.
		bool IsSet() const { return enqueueJob != nullptr; }
	};
}
#pragma once

namespace Quanta
{
	// A piece of work Quanta gives to the job system.
	using JobCallback = void(void* jobContext);

	// Runs job(jobContext) exactly once and returns a handle for it.
	// May instead run it inline and return nullptr: finishJob is then not called for it.
	using EnqueueJobCallback = void* (JobCallback* job, void* jobContext, void* userContext);

	// Blocks until the job is done. Should help run other jobs while it waits.
	using FinishJobCallback = void(void* userJob, void* userContext);

	// Runs Quanta's parallel work on the application's job system instead of Quanta's own threads.
	// Set both callbacks, or neither to use the built-in pool. PhysicsWorldMemoryAllocationOptions::workerCount
	// must be the most jobs that can run at once, including the thread calling TimeStep.
	// Don't call TimeStep from inside a job unless finishJob can help or park while it waits.
	struct JobSystem
	{
		EnqueueJobCallback* enqueueJob = nullptr;
		FinishJobCallback* finishJob = nullptr;
		void* userContext = nullptr;

		bool IsSet() const { return enqueueJob != nullptr; }
	};
}